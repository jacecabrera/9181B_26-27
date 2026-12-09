#ifndef B_TEMPLATE_CHASSIS_CHASSIS_HPP
#define B_TEMPLATE_CHASSIS_CHASSIS_HPP

#include "b_template/util/pidf.hpp"
#include "main.h"
#include <cmath>
#include <cstdint>

namespace b_template {
namespace chassis {

/** How a move went. Autons can ignore it; the PID tuner shows it. */
struct MoveResult {
    double final_error = 0.0;          // inches (drive) or degrees (turn), absolute
    double overshoot = 0.0;            // furthest past the target, same units, >= 0
    double max_heading_error = 0.0;    // drive only: worst drift off the held heading (deg)
    double final_heading_error = 0.0;  // drive only: heading error at the end (deg)
    std::uint32_t time_ms = 0;
    bool settled = false;              // false = timed out (or sensor fault)
};

class Chassis {
public:
    Chassis(pros::MotorGroup& left_motors, pros::MotorGroup& right_motors, pros::IMU& imu);

    /**
     * Drives target_inches (negative = backwards) while holding a heading with the
     * HEADING gains. heading_deg = NaN (default) holds the heading the robot starts at.
     */
    MoveResult drive_distance(double target_inches, utils::PIDF drive_pidf, double timeout_ms = 3000,
                              double heading_deg = std::nan(""));

    /** Heading in degrees, clockwise, 0-360. Takes the short way round. */
    MoveResult turn_to_angle(double target_heading, utils::PIDF turn_pidf, double timeout_ms = 2000);

private:
    double avg_position(pros::MotorGroup& g) const;

    pros::MotorGroup& left_motors;
    pros::MotorGroup& right_motors;
    pros::IMU& imu;
};

} // namespace chassis
} // namespace b_template

#endif
