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
        // Tracking-wheel rotation sensor ports. Make a port negative to reverse that sensor:
        // pushing the robot forward must raise the vertical reading, and pushing it to the
        // right must raise the horizontal reading.
        inline constexpr int ODOM_VERT_PORT  = 18;   // Y wheel (tracks forward/back)
        inline constexpr int ODOM_HORIZ_PORT = 11;   // X wheel (tracks left/right)
        // Offsets are SIGNED: Y_ODOM_CENTER_OFFSET is how far the vertical wheel sits to the
        // RIGHT of center (negative if it is left of center); X_ODOM_CENTER_OFFSET is how far
        // the horizontal wheel sits IN FRONT of center (negative if it is behind).
        inline constexpr double X_ODOM_DIAMETER = 2.0;
        inline constexpr double X_ODOM_CENTER_OFFSET = 3.0; // distance from the center of the odom wheel to the center of the bot as a whole (from a top down view)
        inline constexpr double Y_ODOM_DIAMETER = 2.0;
        inline constexpr double Y_ODOM_CENTER_OFFSET = 3.5;

        // PID constants: these are the DEFAULTS the robot boots with. The controller PID tuner
        // (hold X+B in driver control, no field connected) changes them live and prints new
        // lines to paste here.
inline constexpr double LATERAL_kP = 20.0;    // 1333 deg error -> ~5300 mV at start
inline constexpr double LATERAL_kI = 0.0;
inline constexpr double LATERAL_kD = 10.0;   // derivative is per 10 ms loop, so it needs to be bigger

inline constexpr double ANGULAR_kP = 90.0;
inline constexpr double ANGULAR_kI = 1.5;
inline constexpr double ANGULAR_kD = 290.0;

// Heading correction while driving straight in auton (mV per degree off heading). Starting
// point from the driver heading hold (kP 2.0 on the 127 scale ~= 190 mV/deg); tune it.
inline constexpr double HEADING_kP = 150.0;
inline constexpr double HEADING_kI = 0.0;
inline constexpr double HEADING_kD = 800.0;  // per 10 ms loop, like the others
    }

    static_assert(config::WHEEL_DIAMETER > 0.0 && config::GEAR_RATIO > 0.0,
              "set WHEEL_DIAMETER and GEAR_RATIO in config.hpp");
}

//Changed nullptr to 0.0 because nullptr is not a valid double value and contexpr is not initialized.