#pragma once

#include "main.h"
#include <cstdint>

namespace b_template {
namespace subsystem {

// 5.5w motor, speeds are rpm (-200 to 200)
class Toggle {
public:
    explicit Toggle(int port);

    // driver: hold up = forward, hold down = backward
    void update(pros::Controller& controller);

    void spin(int rpm); // doesn't wait
    void stop();
    void spin_for(int rpm, std::uint32_t ms); // waits

    // rotations of the motor shaft (multiply by the gear ratio if it's geared). negative = backward.
    // waits until done, false if it timed out
    bool spin_rotations(double rotations, int rpm = MAX_RPM, std::uint32_t timeout_ms = 3000);

    static constexpr int MAX_RPM = 200;

private:
    pros::Motor motor_;
};

}
}
