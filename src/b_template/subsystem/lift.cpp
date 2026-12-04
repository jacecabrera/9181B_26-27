#include "b_template/subsystem/lift.hpp"
#include "b_template/util/math_utils.hpp"
#include "config.hpp"
#include <algorithm>
#include <cmath>
#include <mutex>

namespace lc = b_template::config::lift;
static_assert(lc::ROT_PORT != 0, "set config::lift::ROT_PORT (negative if reversed)");

namespace b_template {
namespace subsystem {

namespace {
    constexpr double JOG_LEAD = 15.0;   // target may lead the arm by at most this many degrees
    constexpr double D_FILTER = 0.4;    // derivative low-pass, 1.0 = off

    double wrap180(double a) {
        while (a > 180.0)  a -= 360.0;
        while (a < -180.0) a += 360.0;
        return a;
    }
}

Lift::Lift()
    : lift_motors({2, -12}, pros::MotorGearset::green),   // <- your fixed lift ports
      rot(lc::ROT_PORT),
      pidf(lc::kP, 0.0, lc::kD) {
    pidf.set_derivative_filter(D_FILTER);
}

double Lift::position() const {
    std::int32_t cd = rot.get_angle();                    // centidegrees, 0..35999
    if (cd == PROS_ERR) return std::nan("");
    return wrap180(cd / 100.0 - lc::ZERO_DEG);
}

void Lift::init() {
    lift_motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    if (!task_) {
        task_ = std::make_unique<pros::Task>([this] {
            while (true) {
                update();
                pros::delay(10);
            }
        });
    }
}

void Lift::update() {
    const double pos = position();
    std::lock_guard<pros::Mutex> lock(mtx);

    if (!std::isfinite(pos)) {                            // sensor fault: fail safe
        lift_motors.move_voltage(0);
        return;
    }

    // First good reading: start from where the arm actually is (no jump at startup)
    if (!seeded) {
        goal = sp = pos;
        pidf.reset();
        last_ms = pros::millis();
        seeded = true;
    }

    // Measured loop time instead of assuming 10 ms
    const std::uint32_t now = pros::millis();
    const double dt = std::clamp((now - last_ms) / 1000.0, 0.005, 0.030);
    last_ms = now;

    // Rate-limited setpoint: a big target change can't saturate the output
    const double step = lc::V_MAX * dt;
    sp += std::clamp(goal - sp, -step, step);

    pidf.set_target(sp);
    double g = lc::kG;                                    // linkage / elevator: constant
    // Pivoting arm instead (also add ZERO_ABOVE_HORIZONTAL_DEG to config):
    // double g = lc::kG * std::cos(math::deg_to_rad(pos + lc::ZERO_ABOVE_HORIZONTAL_DEG));

    double out = pidf.compute(pos, 0.0, dt) + g;
    out = std::clamp(out, -12000.0, 12000.0);
    lift_motors.move_voltage(static_cast<std::int32_t>(out));
}

void Lift::set_target(double deg) {
    std::lock_guard<pros::Mutex> lock(mtx);
    goal = std::clamp(deg, lc::MIN_DEG, lc::MAX_DEG);
}

void Lift::jog(double delta) {
    const double pos = position();
    if (!std::isfinite(pos)) return;
    std::lock_guard<pros::Mutex> lock(mtx);
    goal = std::clamp(goal + delta, pos - JOG_LEAD, pos + JOG_LEAD);
    goal = std::clamp(goal, lc::MIN_DEG, lc::MAX_DEG);
}

void Lift::hold() {
    const double pos = position();
    if (!std::isfinite(pos)) return;
    std::lock_guard<pros::Mutex> lock(mtx);
    goal = std::clamp(pos, lc::MIN_DEG, lc::MAX_DEG);
}

double Lift::get_position() const { return position(); }

double Lift::get_target() const {
    std::lock_guard<pros::Mutex> lock(mtx);
    return goal;
}

bool Lift::at_target(double tol) const {
    const double pos = position();
    std::lock_guard<pros::Mutex> lock(mtx);
    return std::isfinite(pos) && std::fabs(goal - pos) < tol && std::fabs(goal - sp) < 0.05;
}

bool Lift::wait_until_settled(std::uint32_t timeout_ms) {
    const std::uint32_t t0 = pros::millis();
    int ok_ms = 0;
    while (pros::millis() - t0 < timeout_ms) {
        ok_ms = at_target() ? ok_ms + 10 : 0;
        if (ok_ms >= 50) return true;
        pros::delay(10);
    }
    return false;                                         // timed out, caller can check
}

} // namespace subsystem
} // namespace b_template