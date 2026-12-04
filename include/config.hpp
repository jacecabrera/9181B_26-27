#pragma once
#include "api.h"

// All measurements are denoted in inches (usually)
namespace b_template {
    namespace config {
        // Lift (positions are lift degrees; 0 = fully down)
        namespace lift {
            inline constexpr int    ROT_PORT = 0;      // TODO: your rotation sensor port, negative if it reads backwards (0 fails the build on purpose)
            inline constexpr double ZERO_DEG = 0.0;    // TODO: sensor angle (deg) with the lift fully down
            inline constexpr double MIN_DEG  = 0.0;
            inline constexpr double MAX_DEG  = 100.0;  // TODO: measure the top

            inline constexpr double kP = 100.0;        // placeholder, tune
            inline constexpr double kD = 8.0;          // placeholder, tune
            inline constexpr double kG = 1200.0;       // TODO: measure (step 8)

            inline constexpr double V_MAX = 120.0;     // deg/s, setpoint speed limit

            inline constexpr double PRESET_DOWN  = 0.0;
            inline constexpr double PRESET_CLEAR = 20.0;  // TODO: replaces the old 280 ms raise
            // Pivoting arm only: inline constexpr double ZERO_ABOVE_HORIZONTAL_DEG = 0.0;
        }

        // Wheel and drive dimensions
        inline constexpr double WHEEL_DIAMETER = 2.75;
        inline constexpr double GEAR_RATIO = 36.0 / 48.0; // driven_gear/driving_gear aka. output/input
        inline constexpr double TRACK_WIDTH = 10.25;        // distance between the midpoints of the left and right side wheels

        // Odom
        inline constexpr double X_ODOM_DIAMETER = 2.0;
        inline constexpr double X_ODOM_CENTER_OFFSET = 3.0; // distance from the center of the odom wheel to the center of the bot as a whole (from a top down view)
        inline constexpr double Y_ODOM_DIAMETER = 2.0;
        inline constexpr double Y_ODOM_CENTER_OFFSET = 3.5;

        // PID constants
inline constexpr double LATERAL_kP = 20.0;    // 1333 deg error -> ~5300 mV at start
inline constexpr double LATERAL_kI = 0.0;
inline constexpr double LATERAL_kD = 10.0;   // derivative is per 10 ms loop, so it needs to be bigger

inline constexpr double ANGULAR_kP = 80.0;
inline constexpr double ANGULAR_kI = 0.0;
inline constexpr double ANGULAR_kD = 400.0;
    }

    static_assert(config::WHEEL_DIAMETER > 0.0 && config::GEAR_RATIO > 0.0,
              "set WHEEL_DIAMETER and GEAR_RATIO in config.hpp");
}

//Changed nullptr to 0.0 because nullptr is not a valid double value and contexpr is not initialized.