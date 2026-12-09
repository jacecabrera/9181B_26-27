#ifndef B_TEMPLATE_SUBSYSTEM_LIFT_HPP
#define B_TEMPLATE_SUBSYSTEM_LIFT_HPP

#include "main.h"
#include <cstdint>

namespace b_template {
namespace subsystem {

class Lift {
public:
    Lift();
    void init();
    void up();      // call while "up" is held; stops at TOP or if the lift jams
    void down();    // call while "down" is held; slows near BOTTOM, stops there or if the lift jams
    void stop();    // brake hold (full current)
    double angle() const;   // degrees above the bottom (0 = bottom, RANGE = top), NaN on error
    bool jammed() const { return jammed_; }   // true while the current press has been cut off by a jam

private:
    enum class Dir { None, Up, Down };

    // Tracks the current press and latches jammed_ if the lift stops moving while powered.
    bool check_jam(Dir dir, double a);
    void set_low_current(bool low);

    pros::MotorGroup lift_motors;
    pros::Rotation   rot;

    Dir           dir_ = Dir::None;
    std::uint32_t last_call_ms_ = 0;      // last up()/down() call, to detect a new press
    std::uint32_t press_start_ms_ = 0;
    std::uint32_t window_start_ms_ = 0;   // stall-check window
    double        window_start_angle_ = 0.0;
    bool          jammed_ = false;
    bool          low_current_ = false;
};

} // namespace subsystem
} // namespace b_template

#endif
