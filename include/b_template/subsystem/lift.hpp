#pragma once

#include "main.h"
#include <cstdint>

namespace b_template {
namespace subsystem {

class Lift {
public:
    Lift();
    // call in initialize(). re-zeroes if the lift is near the bottom, false if it isn't
    bool init();
    void up(); // call every loop while held
    void down();
    void stop();

    // autons: move to deg above the bottom and wait. false if it timed out or jammed.
    // max_rpm 0 = default speed (60)
    bool move_to(double deg, std::uint32_t timeout_ms = 2000, int max_rpm = 0);
    static constexpr int MAX_RPM = 100;
    double angle() const; // degrees above the bottom, nan if the sensor fails
    bool jammed() const { return jammed_; }

private:
    enum class Dir { None, Up, Down };

    // sets jammed_ if the lift stops moving while it's being powered
    bool check_jam(Dir dir, double a);
    void set_low_current(bool low);

    pros::MotorGroup motors_;
    pros::Rotation   rot_;
    double           bottom_raw_;

    Dir           dir_ = Dir::None;
    std::uint32_t last_call_ms_ = 0; // used to tell when a new button press starts
    std::uint32_t press_start_ms_ = 0;
    std::uint32_t window_start_ms_ = 0;
    double        window_start_angle_ = 0.0;
    bool          jammed_ = false;
    bool          low_current_ = false;
};

}
}

