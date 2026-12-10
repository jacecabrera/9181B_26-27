#ifndef B_TEMPLATE_UTIL_TUNING_HPP
#define B_TEMPLATE_UTIL_TUNING_HPP

#include "b_template/util/pidf.hpp"
#include "config.hpp"

// Live PID gains. They boot with the values in config.hpp, and the controller PID tuner changes
// them at runtime. Every chassis move builds its PID from here, so a gain changed in the tuner
// is used by the very next move.
namespace b_template {
namespace tuning {

struct Gains {
    double kP;
    double kI;
    double kD;
};

inline Gains drive   {config::LATERAL_kP, config::LATERAL_kI, config::LATERAL_kD};
inline Gains turn    {config::ANGULAR_kP, config::ANGULAR_kI, config::ANGULAR_kD};
inline Gains swing   {config::SWING_kP,   config::SWING_kI,   config::SWING_kD};
inline Gains heading {config::HEADING_kP, config::HEADING_kI, config::HEADING_kD};

// The integral limit is given in mV of output and turned into an integral cap here, so it stays
// meaningful whatever kI is set to.
inline utils::PIDF make_pid(const Gains& g, double starti, double i_max_mv) {
    const double max_i = (g.kI > 0.0) ? i_max_mv / g.kI : 0.0;
    utils::PIDF pid(g.kP, g.kI, g.kD, 0.0, 0.0, starti, max_i);
    pid.set_output_limit(12000.0);   // anti-windup: no integrating while saturated
    return pid;
}

inline utils::PIDF drive_pid()   { return make_pid(drive,   config::LATERAL_STARTI, config::LATERAL_I_MAX_MV); }
inline utils::PIDF turn_pid()    { return make_pid(turn,    config::ANGULAR_STARTI, config::ANGULAR_I_MAX_MV); }
inline utils::PIDF swing_pid()   { return make_pid(swing,   config::SWING_STARTI,   config::SWING_I_MAX_MV); }
inline utils::PIDF heading_pid() { return make_pid(heading, config::HEADING_STARTI, config::HEADING_I_MAX_MV); }

} // namespace tuning
} // namespace b_template

#endif // B_TEMPLATE_UTIL_TUNING_HPP
