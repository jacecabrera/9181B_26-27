#ifndef B_TEMPLATE_SUBSYSTEM_TOGGLE_MECHANISM_HPP
#define B_TEMPLATE_SUBSYSTEM_TOGGLE_MECHANISM_HPP

#include "main.h"
#include <cstdint>

// Driver control: hold Up to go forward, hold Down to go backward, release to stop.
void toggle_update(pros::Controller& controller);

// Autons. Speeds are rpm, -200..200 (green cartridge); negative spins backward.
void toggle_spin(int rpm);                          // start spinning and return right away
void toggle_stop();                                 // stop spinning
void toggle_spin_for(int rpm, std::uint32_t ms);    // spin for `ms`, then stop (blocks)

#endif
