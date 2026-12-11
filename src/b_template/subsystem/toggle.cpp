#include "b_template/subsystem/toggle.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace b_template {
namespace subsystem {

// 5.5w has the same speed and encoder counts as a green 11w, so it's set to green
Toggle::Toggle(int port)
    : motor_(port, pros::MotorGearset::green, pros::MotorEncoderUnits::degrees) {}

void Toggle::update(pros::Controller& controller) {
    if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_UP)) {
        motor_.move_velocity(MAX_RPM);
    } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN)) {
        motor_.move_velocity(-MAX_RPM);
    } else {
        motor_.move_velocity(0);
    }
}

void Toggle::spin(int rpm) {
    motor_.move_velocity(std::clamp(rpm, -MAX_RPM, MAX_RPM));
}

void Toggle::stop() {
    motor_.move_velocity(0);
}

void Toggle::spin_for(int rpm, std::uint32_t ms) {
    spin(rpm);
    pros::delay(ms);
    stop();
}

bool Toggle::spin_rotations(double rotations, int rpm, std::uint32_t timeout_ms) {
    constexpr double TOL_DEG = 5.0;
    const int speed = std::clamp(std::abs(rpm), 1, MAX_RPM);
    const double target = rotations * 360.0;

    motor_.tare_position();
    motor_.move_absolute(target, speed); // motor handles the position control

    const std::uint32_t start = pros::millis();
    bool reached = false;
    while (pros::millis() - start < timeout_ms) {
        const double pos = motor_.get_position();
        if (std::isfinite(pos) && pos != PROS_ERR_F && std::fabs(target - pos) <= TOL_DEG) {
            reached = true;
            break;
        }
        pros::delay(10);
    }
    stop();
    if (!reached) {
        std::printf("[toggle] timed out at %.2f of %.2f rotations\n", motor_.get_position() / 360.0,
                    rotations);
    }
    return reached;
}

}
}
