#ifndef B_TEMPLATE_SUBSYSTEM_LIFT_HPP
#define B_TEMPLATE_SUBSYSTEM_LIFT_HPP

#include "b_template/util/pidf.hpp"
#include "main.h"
#include <memory>

namespace b_template {
namespace subsystem {

class Lift {
public:
    Lift();

    void init();                                   // call once from initialize()

    void set_target(double deg);                   // go to a height (lift degrees)
    void jog(double delta_deg);                    // nudge the target (driver control)
    void hold();                                   // freeze target at current position

    double get_position() const;
    double get_target() const;
    bool   at_target(double tol = 1.5) const;
    bool   wait_until_settled(std::uint32_t timeout_ms = 1500);

private:
    double position() const;                       // NaN if the sensor fails
    void   update();                               // run by the internal task

    pros::MotorGroup lift_motors;
    pros::Rotation   rot;
    utils::PIDF      pidf;

    mutable pros::Mutex mtx;
    std::unique_ptr<pros::Task> task_;

    double goal = 0.0;                             // where we want to end up
    double sp = 0.0;                               // rate-limited setpoint the PID tracks
    bool   seeded = false;                         // goal/sp copied from the sensor yet?
    std::uint32_t last_ms = 0;
};

} // namespace subsystem
} // namespace b_template

#endif // B_TEMPLATE_SUBSYSTEM_LIFT_HPP