#ifndef B_TEMPLATE_CHASSIS_CHASSIS_HPP
#define B_TEMPLATE_CHASSIS_CHASSIS_HPP

#include "config.hpp"
#include "main.h"
#include <cmath>
#include <cstdint>

namespace b_template {
namespace chassis {

/** Why a move ended. */
enum class ExitReason {
    Settled,       // inside the small window and stopped
    LargeWindow,   // inside the large window long enough ("close enough")
    EarlyExit,     // reached early_exit: motors left running for the next move (chaining)
    Stalled,       // stopped outside the small window too long (blocked / stuck)
    Timeout,
    SensorFault,
};
/** Two-letter code for the controller screen: OK LG EE ST TO SF. */
const char* exit_code(ExitReason r);

/**
 * When a move counts as finished. Drive units: inches and in/s. Turn/swing: degrees and deg/s.
 * A move ends at the first of: small window, large window, stall, or its timeout.
 */
struct ExitConditions {
    double        small_error;   // settled once inside this...
    std::uint32_t small_ms;      // ...and slower than stop_speed for this long
    double        large_error;   // "close enough" once inside this...
    std::uint32_t large_ms;      // ...for this long, moving or not (0 = off)
    double        stop_speed;    // below this counts as stopped
    std::uint32_t stall_ms;      // stopped OUTSIDE the large window this long = stalled (0 = off)
};

inline ExitConditions drive_exits() {
    using namespace config;
    return {DRIVE_SMALL_ERROR, DRIVE_SMALL_MS, DRIVE_LARGE_ERROR, DRIVE_LARGE_MS,
            DRIVE_STOP_SPEED, DRIVE_STALL_MS};
}
inline ExitConditions turn_exits() {
    using namespace config;
    return {TURN_SMALL_ERROR, TURN_SMALL_MS, TURN_LARGE_ERROR, TURN_LARGE_MS,
            TURN_STOP_SPEED, TURN_STALL_MS};
}
inline ExitConditions swing_exits() {
    using namespace config;
    return {SWING_SMALL_ERROR, SWING_SMALL_MS, SWING_LARGE_ERROR, SWING_LARGE_MS,
            SWING_STOP_SPEED, SWING_STALL_MS};
}

/** How a move went. Autons can ignore it; the PID tuner shows it. */
struct MoveResult {
    double final_error = 0.0;          // inches (drive) or degrees (turn/swing), absolute
    double overshoot = 0.0;            // furthest past the target, same units, >= 0
    double max_heading_error = 0.0;    // drive only: worst drift off the held heading (deg)
    double final_heading_error = 0.0;  // drive only: heading error at the end (deg)
    std::uint32_t time_ms = 0;
    ExitReason exit = ExitReason::Timeout;
    bool settled = false;              // true for Settled, LargeWindow and EarlyExit
};

constexpr double FULL_SPEED = 12000.0;   // mV

/**
 * Options for drive_distance. Every field has a default, so set only what you need, IN THIS
 * ORDER (C++ designated initializers must follow declaration order):
 *     drive_chassis.drive_distance(24, {.timeout_ms = 2000, .min_mv = 6000, .early_exit = 4});
 */
struct DriveOptions {
    std::uint32_t timeout_ms = 3000;
    double max_mv = FULL_SPEED;         // power cap
    // Chaining: never drop below min_mv (keeps the robot moving into the next move), and end
    // the move without braking once within early_exit inches. Use both together, and finish
    // every chain with a normal move, or the robot keeps driving.
    double min_mv = 0.0;
    double early_exit = 0.0;            // inches, 0 = off
    // Heading to hold. NaN = the heading at the start, or the target of a turn that just
    // early-exited into this drive.
    double heading = std::nan("");
    // > 0: drive at this power until DRIVE_HANDOFF_IN inches out, then the PID takes over.
    double cruise_mv = 0.0;
    ExitConditions exits = drive_exits();
};

/** Options for turn_to_angle / swing_to_angle. Same rules as DriveOptions. */
struct TurnOptions {
    std::uint32_t timeout_ms = 2000;
    double max_mv = FULL_SPEED;
    double min_mv = 0.0;
    double early_exit = 0.0;            // degrees, 0 = off
    ExitConditions exits = turn_exits();
};
inline TurnOptions swing_defaults() {
    TurnOptions o;
    o.timeout_ms = 2500;
    o.exits = swing_exits();
    return o;
}

/** Which side drives in a swing turn; the other side holds still. */
enum class Side { Left, Right };

class Chassis {
public:
    Chassis(pros::MotorGroup& left_motors, pros::MotorGroup& right_motors, pros::IMU& imu);

    /**
     * Drives target_inches (negative = backwards) while holding a heading with the HEADING
     * gains. Uses the LATERAL gains from b_template::tuning (the tuner's live values).
     */
    MoveResult drive_distance(double target_inches, DriveOptions opt = {});

    // Where cruise_mv hands off to the PID. If fast drives overshoot, raise it; if they creep
    // at the end, lower it.
    static constexpr double DRIVE_HANDOFF_IN = 6.0;

    /** Point turn to a heading (degrees, clockwise, 0-360). Takes the short way round. */
    MoveResult turn_to_angle(double target_heading, TurnOptions opt = {});

    /**
     * Point turn BY an amount from where the robot points now: positive = clockwise. Any size
     * and direction you ask for (turn_by(360) does a full turn; turn_by(-180) always goes
     * counter-clockwise), unlike turn_to_angle which always takes the short way.
     */
    MoveResult turn_by(double degrees, TurnOptions opt = {});

    /**
     * Swing turn to a heading: only `moving` drives, the other side brake-holds, so the robot
     * pivots around the held side. Uses the SWING gains.
     * Left side forward turns clockwise; right side forward turns counter-clockwise.
     */
    MoveResult swing_to_angle(double target_heading, Side moving, TurnOptions opt = swing_defaults());
    /** Swing turn BY an amount (positive = clockwise), any size and direction. */
    MoveResult swing_by(double degrees, Side moving, TurnOptions opt = swing_defaults());

    /**
     * Measure drive_distance with an unpowered tracking wheel instead of the drive motors, so
     * wheel slip or a skid while braking still counts. right_offset_in: how far the wheel sits
     * right of center (negative = left), used to cancel heading corrections. If the wheel or
     * IMU can't be read when a drive starts, that drive falls back to the motor encoders.
     */
    void set_tracking_wheel(pros::Rotation* wheel, double diameter_in, double right_offset_in);

private:
    enum class TurnMode { Point, SwingLeft, SwingRight };
    // relative = false: target is a heading, short way round.
    // relative = true:  target is degrees to turn from now, tracked on the unwrapped rotation.
    MoveResult run_turn(double target, bool relative, TurnMode mode, const TurnOptions& opt);

    double avg_position(pros::MotorGroup& g) const;
    bool   wheel_travel_in(double& inches) const;     // tracking wheel + offset correction

    pros::Rotation* track_wheel_ = nullptr;
    double track_diameter_ = 0.0;
    double track_offset_ = 0.0;

    // Forward power a drive left running when it early-exited, so the next drive's slew
    // starts from there instead of from 0 (no dip in the middle of a chain).
    double carry_mv_ = 0.0;
    // Target of a turn/swing that early-exited: the next drive holds this heading (unless it
    // is given one), not whatever the still-rotating robot points at when the drive starts.
    double chain_heading_ = std::nan("");

    pros::MotorGroup& left_motors;
    pros::MotorGroup& right_motors;
    pros::IMU& imu;
};

} // namespace chassis
} // namespace b_template

#endif
