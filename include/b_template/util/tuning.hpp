#ifndef B_TEMPLATE_UTIL_TUNING_HPP
#define B_TEMPLATE_UTIL_TUNING_HPP

#include "b_template/util/pidf.hpp"
#include "config.hpp"

// Live PID gains. They boot with the values in config.hpp, and the controller PID tuner changes
// them at runtime. Everything that builds a PID (autons, test moves) reads from here, so a gain
// changed in the tuner is used by the very next move.
namespace b_template {
namespace tuning {

struct Gains {
    double kP;
    double kI;
    double kD;
};

inline Gains drive   {config::LATERAL_kP, config::LATERAL_kI, config::LATERAL_kD};
inline Gains turn    {config::ANGULAR_kP, config::ANGULAR_kI, config::ANGULAR_kD};
inline Gains heading {config::HEADING_kP, config::HEADING_kI, config::HEADING_kD};

// starti / max_i are kept here so autons and the tuner build identical controllers.
inline utils::PIDF drive_pid()   { return utils::PIDF(drive.kP,   drive.kI,   drive.kD,   0.0, 0.0, 200.0, 2000.0); }
inline utils::PIDF turn_pid()    { return utils::PIDF(turn.kP,    turn.kI,    turn.kD,    0.0, 0.0, 15.0,  2000.0); }
inline utils::PIDF heading_pid() { return utils::PIDF(heading.kP, heading.kI, heading.kD, 0.0, 0.0, 5.0,   500.0); }

} // namespace tuning
} // namespace b_template

#endif // B_TEMPLATE_UTIL_TUNING_HPP
