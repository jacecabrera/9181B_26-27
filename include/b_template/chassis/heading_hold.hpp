#pragma once

#include "main.h"
#include "drive_accel.hpp"
#include "config.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>


/* Driver-control for driving straight
With the turn stick neutral and throttle applied, latches the IMU heading
and adjusts left/right motor power (PD) to hold it. Inactive while turning.
*/
// Set to false to disable telemetry printing during competition matches
constexpr bool HEADING_DEBUG = false;

struct PIDController {
    double kp;
    double kd;

    double calculate_p(double error) {
        return kp * error;
    }

    // heading_rate = how fast the HEADING is changing (deg/s, clockwise positive). The error
    // is target - heading, so its rate is -heading_rate.
    double calculate_d(double heading_rate) {
        return kd * (-heading_rate);
    }
};

// PID constants (kp, kd) are set in the PIDController initializer inside HeadingHoldSystem
// Automatically catch errors 
struct HeadingHoldSystem {
    PIDController pid{2.0, 0.2};
    bool is_holding = false;
    double target_heading = 0.0;
    std::uint32_t last_turn_time = 0;   // Uses uint32_t to match pros::millis() return type
    std::uint32_t last_print_time = 0;
    bool imu_error_notified = false;

    // Heading rate is measured from the change in heading, not the raw gyro axis, so its sign
    // is right however the IMU is mounted. Samples older than RATE_MAX_GAP_MS are not used.
    double prev_heading = 0.0;
    std::uint32_t prev_heading_ms = 0;
    double heading_rate = 0.0;                     // deg/s, filtered
    static constexpr std::uint32_t RATE_MAX_GAP_MS = 50;
    static constexpr double RATE_FILTER = 0.5;     // new = F * raw + (1 - F) * old

    // Ramped forward power, kept between update() calls so the ramp can build up
    double forward_command = 0.0;
    std::uint32_t previous_update_time_ms = 0;

// Reset current state and error
    void reset() {
        is_holding = false;
        imu_error_notified = false;
        forward_command = 0.0;
        previous_update_time_ms = pros::millis();
        prev_heading_ms = 0;
        heading_rate = 0.0;
    }


    // speed_scale (0-1) caps the final motor power, e.g. to slow the drive while the lift is up.
    void update(pros::Controller& master, pros::MotorGroup& left_mg, pros::MotorGroup& right_mg, pros::Imu& imu,
                double speed_scale = 1.0) {

        int throttle = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y); // Reads vertical position of left joystick
        int turn = master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);    // Reads horizontal position of right joystick
        const int deadband = 5;
        const double error_deadband = 1.0;
        const std::uint32_t latch_delay_ms = 20; // Temporarily increase to ~600 when measuring spin-down on the floor

        // Scaling happens here, after mixing, so turns and heading corrections keep their
        // proportions and the ramp state (forward_command) is unaffected.
        speed_scale = std::clamp(speed_scale, 0.0, 1.0);
        auto drive_raw = [&](int lp, int rp) {
            left_mg.move(std::lround(std::clamp(lp, -127, 127) * speed_scale));
            right_mg.move(std::lround(std::clamp(rp, -127, 127) * speed_scale));
        };

        // Same saturation handling as the heading hold mixing below: if one side would
        // exceed full power, shift both sides down together so the turn is preserved
        auto drive_with_saturation_shift = [&](double left_command, double right_command) {
            double highest_command = std::max(left_command, right_command);
            double lowest_command = std::min(left_command, right_command);

            if (highest_command > 127.0) {
                left_command -= highest_command - 127.0;
                right_command -= highest_command - 127.0;
            } 
            else if (lowest_command < -127.0) {
                left_command += -127.0 - lowest_command;
                right_command += -127.0 - lowest_command;
            }
            drive_raw(std::lround(left_command), std::lround(right_command));
        };

        // Measures real time since the last update, then ramps the forward power.
        // Turn is converted with the same deadband but never ramped, so it has no delay.
        std::uint32_t now_ms = pros::millis();
        double seconds_since_last_update = (now_ms - previous_update_time_ms) / 1000.0;
        previous_update_time_ms = now_ms;
        forward_command = b_template::drive_accel::ramp_forward_command(
            throttle, forward_command, seconds_since_last_update, deadband);
        double turn_command = b_template::drive_accel::stick_to_command(turn, deadband);
        {   // Turn sensitivity and curve (config::driver)
            namespace dc = b_template::config::driver;
            const double frac = std::fabs(turn_command) / b_template::drive_accel::FULL_COMMAND;
            turn_command = std::copysign(std::pow(frac, dc::TURN_CURVE) * dc::TURN_SENSITIVITY *
                                         b_template::drive_accel::FULL_COMMAND, turn_command);
        }


        // Both sticks neutral: release hold and stop
        if (std::abs(throttle) <= deadband && std::abs(turn) <= deadband) {
            is_holding = false;
            drive_raw(std::lround(forward_command), std::lround(forward_command));
            return;
        }

        // Active turning: bypass hold, update last turn timestamp continuously
        if (std::abs(turn) > deadband) {
            is_holding = false;
            last_turn_time = pros::millis();
            drive_with_saturation_shift(forward_command + turn_command, forward_command - turn_command);
            return;
        }

        // Ensures IMU readings with fallback and single-fire error notification
        double current_heading = imu.get_heading();
        if (!std::isfinite(current_heading) || current_heading == PROS_ERR_F) {
            if (!imu_error_notified) {
                master.rumble(".---");
                if constexpr (HEADING_DEBUG) {
                    std::printf("[HeadingHold] ERROR: invalid IMU read\n");
                }
                imu_error_notified = true;
            }
            drive_raw(std::lround(forward_command), std::lround(forward_command));
            return;
        }

        // Heading rate from consecutive readings (wrapped, so 359 -> 1 is +2 deg)
        std::uint32_t current_time = pros::millis();
        if (prev_heading_ms != 0 && current_time > prev_heading_ms &&
            current_time - prev_heading_ms <= RATE_MAX_GAP_MS) {
            double step = current_heading - prev_heading;
            if (step > 180.0) step -= 360.0;
            if (step < -180.0) step += 360.0;
            const double raw = step / ((current_time - prev_heading_ms) / 1000.0);
            heading_rate = RATE_FILTER * raw + (1.0 - RATE_FILTER) * heading_rate;
        } else {
            heading_rate = 0.0;                       // stale or first sample: no D this loop
        }
        prev_heading = current_heading;
        prev_heading_ms = current_time;

        // Coasts for a short period after turning before latching the heading
        if (!is_holding) {
            if constexpr (HEADING_DEBUG) {
                std::printf("[HeadingHold waiting] elapsed=%lu ms | rate=%.2f deg/s\n",
                            (unsigned long)(current_time - last_turn_time), heading_rate);
            }

            if (current_time - last_turn_time >= latch_delay_ms) {
                target_heading = current_heading;
                is_holding = true;
            } else {
                drive_raw(std::lround(forward_command), std::lround(forward_command));
                return;
            }
        }

        // Error calculation with wrap
        double error = target_heading - current_heading;
        if (error > 180.0) error -= 360.0;
        if (error < -180.0) error += 360.0;

        // Proportional reacts to position error
        // Derivative reacts to gyro rate
        double p_correction = 0.0;
        if (std::abs(error) > error_deadband) {
            double adjusted_error = (error > 0.0) ? (error - error_deadband) : (error + error_deadband);
            p_correction = pid.calculate_p(adjusted_error);
        }
        double d_correction = pid.calculate_d(heading_rate);
        double correction = p_correction + d_correction;

        // Proportional to throttle
        double max_correction = std::min(40.0, 0.3 * std::abs(forward_command));
        correction = std::clamp(correction, -max_correction, max_correction);

        
        // Mix powers
        int left_power = std::lround(forward_command + correction);
        int right_power = std::lround(forward_command - correction);

        // Combines throttle and steering correction into motor powers
        if (left_power > 127) {
            int excess = left_power - 127;
            left_power -= excess;
            right_power -= excess;
        } else if (left_power < -127) {
            int excess = -127 - left_power;
            left_power += excess;
            right_power += excess;
        }
        if (right_power > 127) {
            int excess = right_power - 127;
            left_power -= excess;
            right_power -= excess;
        } else if (right_power < -127) {
            int excess = -127 - right_power;
            left_power += excess;
            right_power += excess;
        }

        // Formats and prints component values every 200ms for tuning and debugging
        if constexpr (HEADING_DEBUG) {
            if (current_time - last_print_time >= 200) {
                std::printf("[HeadingHold] Target: %.2f | Curr: %.2f | Err: %.2f | Rate: %.2f | P: %.2f | D: %.2f | Tot: %.2f\n",
                            target_heading, current_heading, error, heading_rate, p_correction, d_correction, correction);
                last_print_time = current_time;
            }
        }

        drive_raw(left_power, right_power);
    }
};

// Accessible global instance of the heading hold system
extern HeadingHoldSystem heading_hold;