#pragma once

#include "main.h"

namespace b_template {
namespace subsystem {

// no stall cutoff so it keeps gripping. watch motor temp if it's held closed a long time
class Claw {
public:
    explicit Claw(int port, bool reverse = false);
    void init();
    void spin(int power); // -127 to 127
    void stop();

private:
    pros::Motor motor_;
};

}
}

