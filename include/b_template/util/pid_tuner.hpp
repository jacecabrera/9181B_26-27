#ifndef B_TEMPLATE_UTIL_PID_TUNER_HPP
#define B_TEMPLATE_UTIL_PID_TUNER_HPP

#include "main.h"

// Manual PID tuner on the controller. Only works in driver control with NO field / competition
// switch connected.
//
//   Hold X + B (0.5 s)  enter / leave the tuner (leaving prints config.hpp lines to the terminal)
//   Y                   next gain set: DRIVE -> TURN -> SWING -> HEAD (auton straight-line) -> HOLD (driver)
//   Up / Down           pick kP / kI / kD
//   Left / Right        lower / raise it (hold to repeat)
//   X                   step size: fine <-> coarse (x10)
//   A / B               test move: +24 in / -24 in (DRIVE, HEAD), +90 / -90 deg (TURN),
//                       swing +90 on the left side / -90 on the right side (SWING)
//
// Result line: exit code (OK settled, LG large window, ST stalled, TO timeout, SF sensor fault),
// time in ms, final error and overshoot (inches for drives, degrees for turns).
//
// Joystick driving keeps working between tests. The D-pad and the controller screen belong to
// the tuner while it is open.
namespace b_template {
namespace tuner {

/** Call every driver-control loop. Returns true while the tuner is open. */
bool update(pros::Controller& controller);

} // namespace tuner
} // namespace b_template

#endif // B_TEMPLATE_UTIL_PID_TUNER_HPP
