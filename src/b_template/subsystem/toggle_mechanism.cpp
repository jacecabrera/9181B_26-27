#include "b_template/subsystem/toggle_mechanism.hpp"
#include "config.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

// 5.5W motor: fixed 200 rpm and 900 encoder ticks per turn, the same as an 11W motor with a
// green cartridge, so it is set up as green.
static pros::Motor toggle_motor(b_template::config::ports::TOGGLE, pros::MotorGearset::green,
                                pros::MotorEncoderUnits::degrees);

// Max speed in rpm (5.5W motors run at a fixed 200 rpm).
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

bool toggle_spin_rotations(double rotations, int rpm, std::uint32_t timeout_ms) {
    constexpr double TOL_DEG = 5.0;   // close enough to the target to call it done
    const int speed = std::clamp(std::abs(rpm), 1, MAX_VELOCITY);
    const double target = rotations * 360.0;

    toggle_motor.tare_position();
    toggle_motor.move_absolute(target, speed);    // the motor's own position control

    const std::uint32_t start = pros::millis();
    bool reached = false;
    while (pros::millis() - start < timeout_ms) {
        const double pos = toggle_motor.get_position();
        if (std::isfinite(pos) && pos != PROS_ERR_F && std::fabs(target - pos) <= TOL_DEG) {
            reached = true;
            break;
        }
        pros::delay(10);
    }
    toggle_stop();
    if (!reached)
        std::printf("[toggle] %.2f rotations: timed out at %.2f\n", rotations,
                    toggle_motor.get_position() / 360.0);
    return reached;
}
