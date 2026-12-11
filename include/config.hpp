#pragma once
#include "api.h"
#include <cstdint>

// robot constants. distances are in inches unless noted
namespace b_template {
namespace config {
// negative port = reversed motor
namespace ports {
// one 5.5w per side (19 left, 6 right), the rest are blue 11w. the group is set to
// blue, which only matters for the motor encoder readings
inline constexpr std::int8_t DRIVE_LEFT[]  = {-19, -12, -20};
inline constexpr std::int8_t DRIVE_RIGHT[] = {4, 10, 6};
inline constexpr int IMU    = 5;
inline constexpr std::int8_t LIFT_A = -2;
inline constexpr std::int8_t LIFT_B = 14;
inline constexpr int CLAW   = 13;
inline constexpr int TOGGLE = 15;
}

// raw rotation sensor angles. the reading goes down as the lift goes up and wraps
// past 0/360 on the way (34.54 -> 0 -> 359 -> 296)
namespace lift {
inline constexpr int    ROT_PORT = 1;
inline constexpr double BOTTOM = 34.54;
inline constexpr double TOP    = 296.0;
inline constexpr double RANGE  = (BOTTOM > TOP) ? (BOTTOM - TOP) : (BOTTOM - TOP + 360.0); // ~98.5 deg
// if the lift reads within this of BOTTOM at boot, re-zero to that reading
inline constexpr double REZERO_TOLERANCE = 8.0;
// driver drive speed at full lift height (scales linearly from 1.0 at the bottom)
inline constexpr double DRIVE_SCALE_AT_TOP = 0.5;
}

namespace driver {
// max turn speed as a fraction of full power
inline constexpr double TURN_SENSITIVITY = 0.85;
// 1.0 = linear stick, >1 = finer control near center
inline constexpr double TURN_CURVE = 1.0;
}

inline constexpr double WHEEL_DIAMETER = 2.75;
// wheel turns per motor turn (36t motor gear -> 48t wheel gear, 450 rpm at the wheel)
inline constexpr double GEAR_RATIO = 36.0 / 48.0;
inline constexpr double TRACK_WIDTH = 10.25;

// tracking wheels. forward must read positive on the vertical wheel and pushing right
// must read positive on the horizontal one, flip the port sign if not
inline constexpr int ODOM_VERT_PORT  = 11;
inline constexpr int ODOM_HORIZ_PORT = 18; // direction not checked yet
// offsets: vertical wheel = inches right of center, horizontal wheel = inches forward
inline constexpr double X_ODOM_DIAMETER = 2.0;
inline constexpr double X_ODOM_CENTER_OFFSET = 0.75;
inline constexpr double Y_ODOM_DIAMETER = 2.0;
inline constexpr double Y_ODOM_CENTER_OFFSET = 0.0;

// auton pid gains (boot defaults, the controller tuner prints new values to paste here)
// output is mv (12000 = full). lateral error is inches, everything else is degrees.
// ki and kd are per second. starti = error where the integral starts building,
// i_max_mv = most the integral can add
inline constexpr double LATERAL_kP = 975.0;
inline constexpr double LATERAL_kI = 25.0;
inline constexpr double LATERAL_kD = 49.0;
inline constexpr double LATERAL_STARTI   = 3.0;
inline constexpr double LATERAL_I_MAX_MV = 2000.0;

inline constexpr double ANGULAR_kP = 115.0;
inline constexpr double ANGULAR_kI = 167.5;
inline constexpr double ANGULAR_kD = 5.4;
inline constexpr double ANGULAR_STARTI   = 15.0;
inline constexpr double ANGULAR_I_MAX_MV = 3300.0;

// swing turns, still needs tuning
inline constexpr double SWING_kP = 220.0;
inline constexpr double SWING_kI = 0.0;
inline constexpr double SWING_kD = 10.8;
inline constexpr double SWING_STARTI   = 15.0;
inline constexpr double SWING_I_MAX_MV = 3300.0;

// keeps auton drives straight
inline constexpr double HEADING_kP = 150.0;
inline constexpr double HEADING_kI = 0.0;
inline constexpr double HEADING_kD = 8.0;
inline constexpr double HEADING_STARTI   = 5.0;
inline constexpr double HEADING_I_MAX_MV = 1000.0;

// exit conditions, a move ends on whichever happens first:
//   small - within SMALL_ERROR and slower than STOP_SPEED for SMALL_MS
//   large - within LARGE_ERROR for LARGE_MS
//   stall - slower than STOP_SPEED outside the large window for STALL_MS
//   or the move's timeout
inline constexpr double        DRIVE_SMALL_ERROR = 0.5;
inline constexpr std::uint32_t DRIVE_SMALL_MS    = 60;
inline constexpr double        DRIVE_LARGE_ERROR = 2.0;
inline constexpr std::uint32_t DRIVE_LARGE_MS    = 500;
inline constexpr double        DRIVE_STOP_SPEED  = 2.0; // in/s
inline constexpr std::uint32_t DRIVE_STALL_MS    = 300;

inline constexpr double        TURN_SMALL_ERROR  = 0.5;
inline constexpr std::uint32_t TURN_SMALL_MS     = 50;
inline constexpr double        TURN_LARGE_ERROR  = 2.0;
inline constexpr std::uint32_t TURN_LARGE_MS     = 400;
inline constexpr double        TURN_STOP_SPEED   = 10.0; // deg/s
inline constexpr std::uint32_t TURN_STALL_MS     = 300;

inline constexpr double        SWING_SMALL_ERROR = 1.0;
inline constexpr std::uint32_t SWING_SMALL_MS    = 50;
inline constexpr double        SWING_LARGE_ERROR = 3.0;
inline constexpr std::uint32_t SWING_LARGE_MS    = 400;
inline constexpr double        SWING_STOP_SPEED  = 10.0; // deg/s
inline constexpr std::uint32_t SWING_STALL_MS    = 300;

// max rise in drive power per second so the wheels don't slip at the start (0 = off)
inline constexpr double DRIVE_SLEW_MV_PER_S = 60000.0;

// minimum push when the robot stops short of the target. lower if it rocks back and
// forth, raise if it stalls short
inline constexpr double DRIVE_STICTION_MV = 1000.0;
inline constexpr double TURN_STICTION_MV  = 1000.0;
inline constexpr double SWING_STICTION_MV = 1500.0;

// scales auton output by nominal / battery voltage so moves act the same on any charge
inline constexpr bool   VOLTAGE_COMP = true;
inline constexpr double NOMINAL_BATTERY_MV = 12800.0;
}

static_assert(config::WHEEL_DIAMETER > 0.0 && config::GEAR_RATIO > 0.0,
              "set WHEEL_DIAMETER and GEAR_RATIO in config.hpp");
}
