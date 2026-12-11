#pragma once

#include "b_template/util/pidf.hpp"
#include "config.hpp"

// live gains. start from config.hpp and the tuner changes them while the robot is on, every
// move rebuilds its pid from here so changes apply right away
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

// i_max_mv is converted to an integral cap so it means the same thing for any ki
inline util::PIDF make_pid(const Gains& g, double starti, double i_max_mv) {
    const double max_i = (g.kI > 0.0) ? i_max_mv / g.kI : 0.0;
    util::PIDF pid(g.kP, g.kI, g.kD, 0.0, 0.0, starti, max_i);
    pid.set_output_limit(12000.0); // anti windup
    return pid;
}

inline util::PIDF drive_pid()   { return make_pid(drive,   config::LATERAL_STARTI, config::LATERAL_I_MAX_MV); }
inline util::PIDF turn_pid()    { return make_pid(turn,    config::ANGULAR_STARTI, config::ANGULAR_I_MAX_MV); }
inline util::PIDF swing_pid()   { return make_pid(swing,   config::SWING_STARTI,   config::SWING_I_MAX_MV); }
inline util::PIDF heading_pid() { return make_pid(heading, config::HEADING_STARTI, config::HEADING_I_MAX_MV); }

}
}

