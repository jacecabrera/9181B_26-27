#pragma once

#include "config.hpp"
#include "main.h"
#include <cmath>
#include <cstdint>

namespace b_template {
namespace chassis {

enum class ExitReason {
    Settled, // in the small window and stopped
    LargeWindow, // sat in the large window long enough
    EarlyExit, // hit early_exit, motors left running for the next move
    Stalled, // stopped outside the large window
    Timeout,
    SensorFault,
};
// two letter code for the controller screen (OK LG EE ST TO SF)
const char* exit_code(ExitReason r);

// drive units are in and in/s, turn units are deg and deg/s. see config.hpp for what each does
struct ExitConditions {
    double        small_error;
    std::uint32_t small_ms;
    double        large_error;
    std::uint32_t large_ms; // 0 = off
    double        stop_speed;
    std::uint32_t stall_ms; // 0 = off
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

// returned by every move, mostly used by the tuner
struct MoveResult {
    double final_error = 0.0;
    double overshoot = 0.0;
    double max_heading_error = 0.0; // drives only
    double final_heading_error = 0.0; // drives only
    std::uint32_t time_ms = 0;
    ExitReason exit = ExitReason::Timeout;
    bool settled = false; // true for settled, large window and early exit
};

constexpr double FULL_SPEED = 12000.0; // mv

// options have to be listed in this order when using {.name = value}
struct DriveOptions {
    std::uint32_t timeout_ms = 3000;
    double max_mv = FULL_SPEED;
    // chaining: keep at least min_mv and exit without braking inside early_exit inches.
    // always end a chain with a normal move or the robot keeps going
    double min_mv = 0.0;
    double early_exit = 0.0;
    // nan = hold the starting heading (or the target of a turn that chained into this drive)
    double heading = std::nan("");
    // fixed power until DRIVE_HANDOFF_IN from the target, then pid
    double cruise_mv = 0.0;
    ExitConditions exits = drive_exits();
};

struct TurnOptions {
    std::uint32_t timeout_ms = 2000;
    double max_mv = FULL_SPEED;
    double min_mv = 0.0;
    double early_exit = 0.0; // degrees
    ExitConditions exits = turn_exits();
};
inline TurnOptions swing_defaults() {
    TurnOptions o;
    o.timeout_ms = 2500;
    o.exits = swing_exits();
    return o;
}

// the side that drives during a swing, the other side holds
enum class Side { Left, Right };

class Chassis {
public:
    Chassis(pros::MotorGroup& left_motors, pros::MotorGroup& right_motors, pros::Imu& imu);

    // negative = backwards. holds heading with the heading gains
    MoveResult drive_distance(double target_inches, DriveOptions opt = {});

    // raise if cruise drives overshoot, lower if they creep at the end
    static constexpr double DRIVE_HANDOFF_IN = 6.0;

    // absolute heading, takes the short way around
    MoveResult turn_to_angle(double target_heading, TurnOptions opt = {});

    // relative turn, + = clockwise. goes the direction given (turn_by(360) does a full spin)
    MoveResult turn_by(double degrees, TurnOptions opt = {});

    // left side forward turns clockwise, right side forward turns counterclockwise
    MoveResult swing_to_angle(double target_heading, Side moving, TurnOptions opt = swing_defaults());
    MoveResult swing_by(double degrees, Side moving, TurnOptions opt = swing_defaults());

    // drives measure with this wheel so slip doesn't count. falls back to the motor encoders
    // if it can't be read
    void set_tracking_wheel(pros::Rotation* wheel, double diameter_in, double right_offset_in);

private:
    enum class TurnMode { Point, SwingLeft, SwingRight };
    // relative turns track imu rotation (unwrapped) instead of heading
    MoveResult run_turn(double target, bool relative, TurnMode mode, const TurnOptions& opt);

    double avg_position(pros::MotorGroup& g) const;
    bool   wheel_travel_in(double& inches) const;

    pros::Rotation* track_wheel_ = nullptr;
    double track_diameter_ = 0.0;
    double track_offset_ = 0.0;

    // power left running by a chained drive, so the next drive's slew starts from it
    double carry_mv_ = 0.0;
    // target of a chained turn, held by the next drive
    double chain_heading_ = std::nan("");

    pros::MotorGroup& left_motors_;
    pros::MotorGroup& right_motors_;
    pros::Imu& imu_;
};

}
}

