#pragma once
#include "api.h"
#include <cstdint>

// All measurements are denoted in inches (usually)
namespace b_template {
    namespace config {
        // ---- Ports (negative = reversed) ----------------------------------------------------
        namespace ports {
            // Drive: blue 11W motors plus one 5.5W per side (left 19, right 6). The 5.5W motors run
            // at a fixed 200 rpm, so they need their own 3:1 speed-up gearing to match the blues.
            // The whole group is labelled blue, which only affects motor encoder readings (the
            // fallback when the tracking wheel fails, and the wheel/motor ratio warning).
            inline constexpr std::int8_t DRIVE_LEFT[]  = {-19, -12, -20};   // -19 = 5.5W
            inline constexpr std::int8_t DRIVE_RIGHT[] = {4, 10, 6};        //   6 = 5.5W
            inline constexpr int IMU    = 5;
            inline constexpr std::int8_t LIFT_A = -2;
            inline constexpr std::int8_t LIFT_B = 14;
            inline constexpr int CLAW   = 13;
            inline constexpr int TOGGLE = 15;
            // Rotation sensors: lift::ROT_PORT, ODOM_VERT_PORT, ODOM_HORIZ_PORT below.
        }

        // Lift: raw rotation sensor angles (deg). The raw angle FALLS as the lift rises and
        // passes through the 0/360 seam on the way up (34.54 -> 0 -> 359 -> 296).
        namespace lift {
            inline constexpr int    ROT_PORT = 1;
            inline constexpr double BOTTOM = 34.54;   // raw angle with the lift on the bottom stop
            inline constexpr double TOP    = 296.0;   // raw angle with the lift on the top stop
            inline constexpr double RANGE  = (BOTTOM > TOP) ? (BOTTOM - TOP) : (BOTTOM - TOP + 360.0);  // ~98.5 deg of travel
            // At boot, if the raw angle is within this many degrees of BOTTOM, that reading
            // becomes the bottom (absorbs a sensor that shifted slightly). Further off, BOTTOM is
            // kept and the controller warns: start the robot with the lift down.
            inline constexpr double REZERO_TOLERANCE = 8.0;
            // Driver control: drive speed scales down linearly as the lift rises, from 100% at
            // the bottom to this fraction at the top. Also used if the lift sensor can't be read.
            inline constexpr double DRIVE_SCALE_AT_TOP = 0.5;
        }

        // Driver control: turning (right stick X)
        namespace driver {
            // Top turn speed as a fraction of full power. 1.0 = full stick turns at full power;
            // 0.7 = full stick turns at 70%. Lower it if the robot turns too fast to control.
            inline constexpr double TURN_SENSITIVITY = 0.85;
            // Shape of the stick: 1.0 = linear. Above 1 gives finer control near the center and
            // still reaches full TURN_SENSITIVITY at full stick (2.0 = half stick gives 25%).
            // Below 1 makes small stick moves turn harder.
            inline constexpr double TURN_CURVE = 1.0;
        }

        // Wheel and drive dimensions
        inline constexpr double WHEEL_DIAMETER = 2.75;
        // Wheel turns per motor turn: 36T gear on the motor driving a 48T gear on the wheel
        // (blue 600 rpm -> 450 rpm at the wheel).
        inline constexpr double GEAR_RATIO = 36.0 / 48.0;
        inline constexpr double TRACK_WIDTH = 10.25;        // distance between the midpoints of the left and right side wheels

        // Odom
        // Tracking-wheel rotation sensor ports. Make a port negative to reverse that sensor:
        // pushing the robot forward must raise the vertical reading, and pushing it to the
        // right must raise the horizontal reading.
        inline constexpr int ODOM_VERT_PORT  = 11;   // Y wheel (tracks forward/back); reads + driving forward
        inline constexpr int ODOM_HORIZ_PORT = 18;   // X wheel (tracks left/right); direction not yet checked
        // Offsets are SIGNED: Y_ODOM_CENTER_OFFSET is how far the vertical wheel sits to the
        // RIGHT of center (negative if it is left of center); X_ODOM_CENTER_OFFSET is how far
        // the horizontal wheel sits IN FRONT of center (negative if it is behind).
        inline constexpr double X_ODOM_DIAMETER = 2.0;
        inline constexpr double X_ODOM_CENTER_OFFSET = 0.75; // distance from the center of the odom wheel to the center of the bot as a whole (from a top down view)
        inline constexpr double Y_ODOM_DIAMETER = 2.0;
        inline constexpr double Y_ODOM_CENTER_OFFSET = 0.0;   // centered left-right

        // ---- Auton PID gains ---------------------------------------------------------------
        // These are the DEFAULTS the robot boots with. The controller PID tuner (hold X+B in
        // driver control, no field connected) changes them live and prints lines to paste here.
        //
        // Units (all moves): output is mV, 12000 = full power.
        //   LATERAL error is INCHES; ANGULAR / SWING / HEADING error is DEGREES.
        //   kP = mV per unit of error.
        //   kI = mV per (unit * second).   kD = mV per (unit / second), i.e. per in/s or deg/s.
        // STARTI: the integral only builds within this much error. I_MAX_MV: most the integral
        // can ever add, in mV (so it means the same thing whatever kI is).
        //
        // Converted from the old per-motor-degree / per-10-ms-loop gains; the robot should act
        // the same, but RETUNE before trusting them (see the tuning notes).
        inline constexpr double LATERAL_kP = 975.0;      // was 10 per motor degree
        inline constexpr double LATERAL_kI = 25.0;        // old kI was capped at 100 mV: it was effectively off
        inline constexpr double LATERAL_kD = 49.0;      // was 200 per 10 ms loop
        inline constexpr double LATERAL_STARTI   = 3.0;  // in
        inline constexpr double LATERAL_I_MAX_MV = 2000.0;

        inline constexpr double ANGULAR_kP = 115.0;
        inline constexpr double ANGULAR_kI = 167.5;      // was 1.65 per loop
        inline constexpr double ANGULAR_kD = 5.4;        // was 540 per loop
        inline constexpr double ANGULAR_STARTI   = 15.0; // deg
        inline constexpr double ANGULAR_I_MAX_MV = 3300.0;

        // Swing turns (one side drives, the other holds). Starting point: about twice the turn
        // gains, since only one side pushes. Untested: tune it.
        inline constexpr double SWING_kP = 220.0;
        inline constexpr double SWING_kI = 0.0;
        inline constexpr double SWING_kD = 10.8;
        inline constexpr double SWING_STARTI   = 15.0;   // deg
        inline constexpr double SWING_I_MAX_MV = 3300.0;

        // Heading correction while driving straight in auton (mV per degree off heading).
        inline constexpr double HEADING_kP = 150.0;
        inline constexpr double HEADING_kI = 0.0;
        inline constexpr double HEADING_kD = 8.0;        // was 800 per loop
        inline constexpr double HEADING_STARTI   = 5.0;  // deg
        inline constexpr double HEADING_I_MAX_MV = 1000.0;

        // ---- Exit conditions (defaults; any move can override them) -----------------------
        // A move ends at the FIRST of:
        //   small: error < SMALL and moving slower than STOP_SPEED, for SMALL_MS  (settled)
        //   large: error < LARGE for LARGE_MS, moving or not          (close enough, give up)
        //   stall: slower than STOP_SPEED OUTSIDE the large window for STALL_MS (stuck; 0 = off)
        //   the move's timeout
        // Drive units: in, in/s. Turn/swing units: deg, deg/s.
        inline constexpr double        DRIVE_SMALL_ERROR = 0.5;
        inline constexpr std::uint32_t DRIVE_SMALL_MS    = 60;
        inline constexpr double        DRIVE_LARGE_ERROR = 2.0;
        inline constexpr std::uint32_t DRIVE_LARGE_MS    = 500;
        inline constexpr double        DRIVE_STOP_SPEED  = 2.0;    // in/s
        inline constexpr std::uint32_t DRIVE_STALL_MS    = 300;

        inline constexpr double        TURN_SMALL_ERROR  = 0.5;
        inline constexpr std::uint32_t TURN_SMALL_MS     = 50;
        inline constexpr double        TURN_LARGE_ERROR  = 2.0;
        inline constexpr std::uint32_t TURN_LARGE_MS     = 400;
        inline constexpr double        TURN_STOP_SPEED   = 10.0;   // deg/s
        inline constexpr std::uint32_t TURN_STALL_MS     = 300;

        inline constexpr double        SWING_SMALL_ERROR = 1.0;
        inline constexpr std::uint32_t SWING_SMALL_MS    = 50;
        inline constexpr double        SWING_LARGE_ERROR = 3.0;
        inline constexpr std::uint32_t SWING_LARGE_MS    = 400;
        inline constexpr double        SWING_STOP_SPEED  = 10.0;   // deg/s
        inline constexpr std::uint32_t SWING_STALL_MS    = 300;

        // ---- Output shaping ----------------------------------------------------------------
        // Drive slew: the most forward power can RISE per second (mV/s). Stops the wheels
        // slipping off the line, which would fool the tracking wheel and the IMU. Braking is
        // never limited. 60000 = 0 to full power in 0.2 s. 0 turns it off.
        inline constexpr double DRIVE_SLEW_MV_PER_S = 60000.0;

        // Static-friction push: when the robot has stopped short OUTSIDE the small window and
        // the PID asks for less than this, push with this much so it actually moves. Lower it
        // if the robot hunts back and forth over the target; raise it if it stalls short.
        // Set to 0 while tuning kP to see what the PID alone does.
        inline constexpr double DRIVE_STICTION_MV = 1000.0;
        inline constexpr double TURN_STICTION_MV  = 1000.0;
        inline constexpr double SWING_STICTION_MV = 1500.0;

        // Battery compensation: auton outputs are scaled by NOMINAL / battery voltage (read
        // at the start of each move, limited to 0.85-1.15x) so a move acts the same on a full
        // or a tired battery. Gains are tuned "at" NOMINAL_BATTERY_MV.
        inline constexpr bool   VOLTAGE_COMP = true;
        inline constexpr double NOMINAL_BATTERY_MV = 12800.0;
    }

    static_assert(config::WHEEL_DIAMETER > 0.0 && config::GEAR_RATIO > 0.0,
              "set WHEEL_DIAMETER and GEAR_RATIO in config.hpp");
}

//Changed nullptr to 0.0 because nullptr is not a valid double value and contexpr is not initialized.