#pragma once
#include <cmath>
#include <algorithm>

// throttle ramping for driver control
namespace b_template {
namespace drive_accel {

inline constexpr double FULL_COMMAND = 127.0;

// rates are fractions of full power per second (2.0 = 0.5 s to full power)

// speed up rate with the stick barely past the deadband
inline constexpr double LIGHT_PUSH_RATE = 1.0;

// speed up rate at full stick
inline constexpr double FULL_PUSH_RATE = 4.0;

// below this fraction of full power, slowing down is instant
inline constexpr double HIGH_SPEED_START_FRACTION = 0.75;

// above it, this is the fastest it can slow down (keeps it from tipping)
inline constexpr double HIGH_SPEED_BRAKE_RATE = 6.0;

// caps the time step if a loop runs long
inline constexpr double LONGEST_STEP_SECONDS = 0.05;

// stick value to command, 0 at the edge of the deadband and 127 at full stick
inline double stick_to_command(int raw_stick, double deadband) {
    double stick_distance = std::fabs(static_cast<double>(raw_stick));
    if (stick_distance <= deadband) {
        return 0.0;
    }
    double push_fraction = (stick_distance - deadband) / (FULL_COMMAND - deadband);
    return std::copysign(push_fraction * FULL_COMMAND, static_cast<double>(raw_stick));
}

// moves the last command toward the stick, call once per loop
inline double ramp_forward_command(int raw_stick,
                                   double previous_command,
                                   double seconds_since_last_update,
                                   double deadband) {
    double step_seconds = std::min(seconds_since_last_update, LONGEST_STEP_SECONDS);
    double target_command = stick_to_command(raw_stick, deadband);

    // switching direction: slow to 0 first, then speed up the other way
    if (target_command * previous_command < 0.0) {
        target_command = 0.0;
    }

    double previous_size = std::fabs(previous_command);
    double target_size   = std::fabs(target_command);
    bool slowing_down = (target_size < previous_size) &&
                        (target_command * previous_command >= 0.0);

    if (slowing_down) {
        if (previous_size <= HIGH_SPEED_START_FRACTION * FULL_COMMAND) {
            return target_command;
        }
        double largest_drop = HIGH_SPEED_BRAKE_RATE * FULL_COMMAND * step_seconds;
        double new_size = std::max(target_size, previous_size - largest_drop);
        return std::copysign(new_size, previous_command);
    }

    // speed up faster the further the stick is pushed
    double push_fraction = target_size / FULL_COMMAND;
    double rate = LIGHT_PUSH_RATE * std::pow(FULL_PUSH_RATE / LIGHT_PUSH_RATE, push_fraction);
    double largest_change = rate * FULL_COMMAND * step_seconds;

    return previous_command +
           std::clamp(target_command - previous_command, -largest_change, largest_change);
}
}
}
