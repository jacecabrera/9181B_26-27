#include "b_template/subsystem/toggle_mechanism.hpp"
#include <algorithm>


// change port later
static pros::Motor toggle_motor(15);

// Max speed in RPM for the green (18:1) cartridge.
static constexpr int MAX_VELOCITY = 200;


// Hold Up to go forward, hold Down to go backward, release to stop
void toggle_update(pros::Controller& controller) {
    if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_UP)) {
        toggle_motor.move_velocity(MAX_VELOCITY);
    } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN)) {
        toggle_motor.move_velocity(-MAX_VELOCITY);
    } else {
        toggle_motor.move_velocity(0);
    }
}

// --- Autons ---

void toggle_spin(int rpm) {
    toggle_motor.move_velocity(std::clamp(rpm, -MAX_VELOCITY, MAX_VELOCITY));
}

void toggle_stop() {
    toggle_motor.move_velocity(0);
}

void toggle_spin_for(int rpm, std::uint32_t ms) {
    toggle_spin(rpm);
    pros::delay(ms);
    toggle_stop();
}
