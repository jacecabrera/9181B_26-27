#ifndef B_TEMPLATE_SUBSYSTEM_LIFT_HPP
#define B_TEMPLATE_SUBSYSTEM_LIFT_HPP

#include "main.h"
#include <cstdint>

namespace b_template {
namespace subsystem {

class Lift {
public:
    Lift();
    // Call once from initialize(). Re-zeroes the bottom if the lift reads near it; returns
    // false (lift not near the bottom, or sensor unreadable) so the caller can warn.
    bool init();
    void up();      // call while "up" is held; slows near TOP, stops there or if the lift jams
    void down();    // call while "down" is held; slows near BOTTOM, stops there or if the lift jams
    void stop();    // brake hold (full current)

    // Autons: drive the lift to `deg` degrees above the bottom (0 = bottom, RANGE = top) and
    // wait until it gets there. The target is clamped inside the safe limits. Slows down as it
    // approaches, then brake-holds. Returns true if it reached the target, false if it timed
    // out, jammed, or lost the sensor. Blocks the calling task.
    // max_rpm: top speed (red cartridge, up to MAX_RPM = 100); 0 = the default jog speed (60).
    bool move_to(double deg, std::uint32_t timeout_ms = 2000, int max_rpm = 0);
    static constexpr int MAX_RPM = 100;
    double angle() const;   // degrees above the bottom (0 = bottom, RANGE = top), NaN on error
    bool jammed() const { return jammed_; }   // true while the current press has been cut off by a jam

private:
    enum class Dir { None, Up, Down };

    // Tracks the current press and latches jammed_ if the lift stops moving while powered.
    bool check_jam(Dir dir, double a);
    void set_low_current(bool low);

    pros::MotorGroup lift_motors;
    pros::Rotation   rot;
    double           bottom_raw_;             // raw angle at the bottom stop (config, or re-zeroed)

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
