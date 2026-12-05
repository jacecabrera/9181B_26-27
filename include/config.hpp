#pragma once
#include "api.h"

// All measurements are denoted in inches (usually)
namespace b_template {
    namespace config {
        // Lift: raw rotation sensor angles (deg)
        // Lift: raw rotation sensor angles (deg). The raw angle FALLS as the lift rises and
        // passes through the 0/360 seam on the way up (34.54 -> 0 -> 359 -> 296).
        namespace lift {
            inline constexpr int    ROT_PORT = 1;
            inline constexpr double BOTTOM = 34.54;   // raw angle with the lift on the bottom stop
            inline constexpr double TOP    = 296.0;   // raw angle with the lift on the top stop
            inline constexpr double RANGE  = (BOTTOM > TOP) ? (BOTTOM - TOP) : (BOTTOM - TOP + 360.0);  // ~98.5 deg of travel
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