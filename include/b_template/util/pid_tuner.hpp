#pragma once

#include "main.h"

// pid tuner on the controller, driver control only and not when plugged into a field
//
//   hold x + b     open / close (closing prints the config lines to the terminal)
//   y              next set: drive, turn, swing, head, hold
//   up / down      pick kp / ki / kd
//   left / right   lower / raise
//   x              fine / coarse steps
//   a / b          test move: +-24 in for drive and head, +-90 deg for turn and swing
//
// result line is exit code, time (ms), final error and overshoot
namespace b_template {
namespace tuner {

// call every driver loop, true while it's open
bool update(pros::Controller& controller);

}
}

