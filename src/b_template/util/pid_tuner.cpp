#include "b_template/util/pid_tuner.hpp"
#include "b_template/util/tuning.hpp"
#include "globals.hpp"
#include <cmath>
#include <cstdio>
#include <cstring>

namespace b_template {
namespace tuner {

namespace {
    // ---- Test moves -------------------------------------------------------------------------
    constexpr double TEST_INCHES = 24.0;
    constexpr double TEST_DEGREES = 90.0;
    constexpr std::uint32_t TEST_DRIVE_TIMEOUT_MS = 3000;
    constexpr std::uint32_t TEST_TURN_TIMEOUT_MS = 2000;

    // ---- Buttons ----------------------------------------------------------------------------
    constexpr std::uint32_t COMBO_MS = 500;        // hold X+B this long to open / close
    constexpr std::uint32_t REPEAT_DELAY_MS = 400; // Left/Right: hold this long, then...
    constexpr std::uint32_t REPEAT_EVERY_MS = 80;  // ...repeat this often
    constexpr std::uint32_t SCREEN_GAP_MS = 55;    // controller drops text sent faster than 50 ms

    enum Set { DRIVE, TURN, SWING, HEAD, HOLD, SET_COUNT };
    const char* const SET_NAMES[SET_COUNT] = {"DRIVE", "TURN", "SWING", "HEAD", "HOLD"};

    struct Param {
        const char* name;
        double* value;
        double step;     // fine step; coarse is x10
    };

    // The parameters of a set. HOLD is the driver-control heading hold (P and D only).
    int params_of(Set s, Param out[3]) {
        switch (s) {
            case DRIVE:
                out[0] = {"kP", &tuning::drive.kP, 10.0};    // mV per inch
                out[1] = {"kI", &tuning::drive.kI, 5.0};
                out[2] = {"kD", &tuning::drive.kD, 2.0};     // mV per in/s
                return 3;
            case TURN:
                out[0] = {"kP", &tuning::turn.kP, 1.0};      // mV per degree
                out[1] = {"kI", &tuning::turn.kI, 5.0};
                out[2] = {"kD", &tuning::turn.kD, 0.1};      // mV per deg/s
                return 3;
            case SWING:
                out[0] = {"kP", &tuning::swing.kP, 2.0};
                out[1] = {"kI", &tuning::swing.kI, 5.0};
                out[2] = {"kD", &tuning::swing.kD, 0.2};
                return 3;
            case HEAD:
                out[0] = {"kP", &tuning::heading.kP, 5.0};
                out[1] = {"kI", &tuning::heading.kI, 5.0};
                out[2] = {"kD", &tuning::heading.kD, 0.5};
                return 3;
            case HOLD:
            default:
                out[0] = {"kP", &heading_hold.pid.kp, 0.1};
                out[1] = {"kD", &heading_hold.pid.kd, 0.02};
                return 2;
        }
    }

    // Edge tracking for one button.
    struct Button {
        bool held = false;
        bool pressed = false;    // went down this loop
        bool released = false;  // went up this loop
        std::uint32_t down_at = 0;
        std::uint32_t last_repeat = 0;

        void update(bool now_held, std::uint32_t now) {
            pressed = now_held && !held;
            released = !now_held && held;
            if (pressed) { down_at = now; last_repeat = now; }
            held = now_held;
        }
        // True on the press, then repeatedly while held.
        bool repeat(std::uint32_t now) {
            if (pressed) return true;
            if (held && now - down_at >= REPEAT_DELAY_MS && now - last_repeat >= REPEAT_EVERY_MS) {
                last_repeat = now;
                return true;
            }
            return false;
        }
    };

    Button btn_a, btn_b, btn_x, btn_y, btn_up, btn_down, btn_left, btn_right;

    bool active = false;
    Set set = DRIVE;
    int sel = 0;
    bool coarse = false;

    std::uint32_t combo_start = 0;
    bool combo_fired = false;
    bool chord = false;          // X and B were held together during this press: ignore their releases

    bool have_result = false;
    chassis::MoveResult last;

    // Controller screen: desired text per line, last text sent, and send pacing.
    char want[3][20];
    char sent[3][20];
    std::uint32_t last_send = 0;
    bool need_clear = false;

    // ---- Terminal output (PROS terminal) ----------------------------------------------------
    void print_set(Set s) {
        Param p[3];
        const int n = params_of(s, p);
        std::printf("[tuner] %-5s", SET_NAMES[s]);
        for (int i = 0; i < n; ++i) std::printf("  %s %.3f", p[i].name, *p[i].value);
        std::printf("\n");
    }

    void print_config() {
        std::printf("\n[tuner] ---- paste into include/config.hpp ----\n");
        std::printf("inline constexpr double LATERAL_kP = %.3f;\n", tuning::drive.kP);
        std::printf("inline constexpr double LATERAL_kI = %.3f;\n", tuning::drive.kI);
        std::printf("inline constexpr double LATERAL_kD = %.3f;\n\n", tuning::drive.kD);
        std::printf("inline constexpr double ANGULAR_kP = %.3f;\n", tuning::turn.kP);
        std::printf("inline constexpr double ANGULAR_kI = %.3f;\n", tuning::turn.kI);
        std::printf("inline constexpr double ANGULAR_kD = %.3f;\n\n", tuning::turn.kD);
        std::printf("inline constexpr double SWING_kP = %.3f;\n", tuning::swing.kP);
        std::printf("inline constexpr double SWING_kI = %.3f;\n", tuning::swing.kI);
        std::printf("inline constexpr double SWING_kD = %.3f;\n\n", tuning::swing.kD);
        std::printf("inline constexpr double HEADING_kP = %.3f;\n", tuning::heading.kP);
        std::printf("inline constexpr double HEADING_kI = %.3f;\n", tuning::heading.kI);
        std::printf("inline constexpr double HEADING_kD = %.3f;\n", tuning::heading.kD);
        std::printf("[tuner] ---- and in include/b_template/chassis/heading_hold.hpp ----\n");
        std::printf("    PIDController pid{%.3f, %.3f};\n", heading_hold.pid.kp, heading_hold.pid.kd);
        std::printf("[tuner] --------------------------------------------\n\n");
    }

    // ---- Screen -----------------------------------------------------------------------------
    void build_screen() {
        Param p[3];
        const int n = params_of(set, p);
        if (sel >= n) sel = 0;

        std::snprintf(want[0], sizeof want[0], "%-5s %s", SET_NAMES[set], coarse ? "COARSE" : "fine");
        std::snprintf(want[1], sizeof want[1], ">%s %.3f", p[sel].name, *p[sel].value);

        if (set == HOLD) {
            std::snprintf(want[2], sizeof want[2], "drive to test");
        } else if (!have_result) {
            std::snprintf(want[2], sizeof want[2], "A+  B-  to test");
        } else if (set == HEAD) {
            std::snprintf(want[2], sizeof want[2], "h%.1f/%.1f %lu", last.max_heading_error,
                          last.final_heading_error, (unsigned long)last.time_ms);
        } else {
            // exit code + time, then final error and overshoot (in or deg)
            std::snprintf(want[2], sizeof want[2], "%s%lu e%.1f o%.1f", chassis::exit_code(last.exit),
                          (unsigned long)last.time_ms, last.final_error, last.overshoot);
        }
        // Pad to the 15-character screen width so old characters get overwritten.
        for (auto& line : want) {
            const std::size_t len = std::strlen(line);
            for (std::size_t i = len; i < 15; ++i) line[i] = ' ';
            line[15] = '\0';
        }
    }

    // Sends at most one line per call, no faster than the controller accepts.
    void flush_screen(pros::Controller& c, std::uint32_t now) {
        if (now - last_send < SCREEN_GAP_MS) return;
        if (need_clear) {
            c.clear();
            need_clear = false;
            last_send = now;
            return;
        }
        for (int i = 0; i < 3; ++i) {
            if (std::strcmp(want[i], sent[i]) != 0) {
                c.set_text(i, 0, want[i]);
                std::strcpy(sent[i], want[i]);
                last_send = now;
                return;
            }
        }
    }

    // ---- Actions ----------------------------------------------------------------------------
    void open(pros::Controller& c) {
        active = true;
        have_result = false;
        sel = 0;
        need_clear = true;
        for (auto& line : sent) line[0] = '\0';
        c.rumble(".");
        std::printf("\n[tuner] OPEN. Y set, Up/Down pick, Left/Right change, X step, A/B test, X+B close\n");
        for (int s = 0; s < SET_COUNT; ++s) print_set(static_cast<Set>(s));
    }

    void close(pros::Controller& c) {
        active = false;
        need_clear = false;
        c.clear();
        c.rumble("..");
        print_config();
    }

    void adjust(int sign) {
        Param p[3];
        const int n = params_of(set, p);
        if (sel >= n) sel = 0;
        double v = *p[sel].value + sign * p[sel].step * (coarse ? 10.0 : 1.0);
        if (v < 0.0) v = 0.0;
        v = std::round(v * 1000.0) / 1000.0;   // keep steps from drifting (0.30000001...)
        *p[sel].value = v;
        std::printf("[tuner] %s %s = %.3f\n", SET_NAMES[set], p[sel].name, v);
    }

    void run_test(int sign) {
        if (set == HOLD) return;   // driver heading hold: test it by driving

        left_mg.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
        right_mg.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
        const chassis::pose before = odometry.get_pose();

        print_set(set);
        if (set == TURN) {
            const double target = std::fmod(imu.get_heading() + sign * TEST_DEGREES + 360.0, 360.0);
            std::printf("[tuner] test: turn %+.0f deg (to %.1f)\n", sign * TEST_DEGREES, target);
            last = drive_chassis.turn_to_angle(target, {.timeout_ms = TEST_TURN_TIMEOUT_MS});
            std::printf("[tuner]   %s | final err %.2f deg | overshoot %.2f deg | %lu ms\n",
                        chassis::exit_code(last.exit), last.final_error, last.overshoot,
                        (unsigned long)last.time_ms);
        } else if (set == SWING) {
            // A: left side drives, clockwise. B: right side drives, counter-clockwise.
            const double target = std::fmod(imu.get_heading() + sign * TEST_DEGREES + 360.0, 360.0);
            const chassis::Side side = (sign > 0) ? chassis::Side::Left : chassis::Side::Right;
            std::printf("[tuner] test: swing %+.0f deg on the %s side (to %.1f)\n", sign * TEST_DEGREES,
                        sign > 0 ? "left" : "right", target);
            last = drive_chassis.swing_to_angle(target, side);
            std::printf("[tuner]   %s | final err %.2f deg | overshoot %.2f deg | %lu ms\n",
                        chassis::exit_code(last.exit), last.final_error, last.overshoot,
                        (unsigned long)last.time_ms);
        } else {
            std::printf("[tuner] test: drive %+.0f in\n", sign * TEST_INCHES);
            last = drive_chassis.drive_distance(sign * TEST_INCHES, {.timeout_ms = TEST_DRIVE_TIMEOUT_MS});
            std::printf("[tuner]   %s | final err %.2f in | overshoot %.2f in | heading max %.2f end %.2f deg | %lu ms\n",
                        chassis::exit_code(last.exit), last.final_error, last.overshoot,
                        last.max_heading_error, last.final_heading_error, (unsigned long)last.time_ms);
        }
        const chassis::pose after = odometry.get_pose();
        std::printf("[tuner]   odom (%.2f, %.2f, %.1f) -> (%.2f, %.2f, %.1f)\n",
                    before.x, before.y, before.theta, after.x, after.y, after.theta);

        have_result = true;
        left_mg.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
        right_mg.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
        heading_hold.reset();      // don't let the driver loop act on stale ramp/heading state
    }
}

bool update(pros::Controller& c) {
    const std::uint32_t now = pros::millis();

    // Never on the field: a competition switch / field control closes it.
    if (pros::competition::is_connected()) {
        if (active) close(c);
        return false;
    }

    btn_a.update(c.get_digital(pros::E_CONTROLLER_DIGITAL_A), now);
    btn_b.update(c.get_digital(pros::E_CONTROLLER_DIGITAL_B), now);
    btn_x.update(c.get_digital(pros::E_CONTROLLER_DIGITAL_X), now);
    btn_y.update(c.get_digital(pros::E_CONTROLLER_DIGITAL_Y), now);
    btn_up.update(c.get_digital(pros::E_CONTROLLER_DIGITAL_UP), now);
    btn_down.update(c.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN), now);
    btn_left.update(c.get_digital(pros::E_CONTROLLER_DIGITAL_LEFT), now);
    btn_right.update(c.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT), now);

    // Hold X + B to open / close.
    if (btn_x.held && btn_b.held) {
        chord = true;
        if (combo_start == 0) combo_start = now;
        if (!combo_fired && now - combo_start >= COMBO_MS) {
            combo_fired = true;
            if (active) close(c); else open(c);
        }
    } else {
        combo_start = 0;
    }
    const bool x_tap = btn_x.released && !chord;
    const bool b_tap = btn_b.released && !chord;
    if (!btn_x.held && !btn_b.held) { chord = false; combo_fired = false; }

    if (!active) return false;

    Param p[3];
    const int n = params_of(set, p);

    if (btn_y.pressed)    { set = static_cast<Set>((set + 1) % SET_COUNT); sel = 0; have_result = false; print_set(set); }
    if (btn_up.pressed)   sel = (sel + n - 1) % n;
    if (btn_down.pressed) sel = (sel + 1) % n;
    if (x_tap)            coarse = !coarse;
    if (btn_left.repeat(now))  adjust(-1);
    if (btn_right.repeat(now)) adjust(+1);

    if (btn_a.released) run_test(+1);
    else if (b_tap)     run_test(-1);

    build_screen();
    flush_screen(c, pros::millis());
    return true;
}

} // namespace tuner
} // namespace b_template
