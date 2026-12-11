#ifndef B_TEMPLATE_SUBSYSTEM_TOGGLE_MECHANISM_HPP
#define B_TEMPLATE_SUBSYSTEM_TOGGLE_MECHANISM_HPP

#include "main.h"
#include <cstdint>

// Driver control: hold Up to go forward, hold Down to go backward, release to stop.
void toggle_update(pros::Controller& controller);

// Autons. Speeds are rpm, -200..200 (5.5W motor, 200 rpm); negative spins backward.
void toggle_spin(int rpm);                          // start spinning and return right away
void toggle_stop();                                 // stop spinning
void toggle_spin_for(int rpm, std::uint32_t ms);    // spin for `ms`, then stop (blocks)

// Spin a set number of rotations of the MOTOR's output shaft (after its cartridge; if the
// mechanism is geared, multiply by the gear ratio yourself). Negative = backward. `rpm` is the
// top speed (sign ignored). Blocks until within ~5 degrees of the target, then stops. Returns
// false on timeout (jammed or too slow) and stops anyway.
bool toggle_spin_rotations(double rotations, int rpm = 200, std::uint32_t timeout_ms = 3000);

#endif
