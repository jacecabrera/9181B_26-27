#pragma once
#include <numbers>
#include <cmath>


namespace b_template {
namespace math {
inline constexpr double PI = std::numbers::pi;


inline constexpr double deg_to_rad(double deg) {
    return deg * (PI / 180.0);
}

inline constexpr double rad_to_deg(double rad) {
    return rad * (180.0 / PI);
}

// gear_ratio = wheel turns per motor turn


inline constexpr double encoder_to_dist(double encoder_deg, double wheel_diameter, double gear_ratio = 1.0) {
    double circumference = PI * wheel_diameter;
    return (encoder_deg / 360.0) * gear_ratio  * circumference;
}

inline constexpr double dist_to_encoder(double wheel_inch, double wheel_diameter, double gear_ratio = 1.0) {
    double circumference = PI * wheel_diameter;
    return (wheel_inch / circumference) * (360.0 / gear_ratio);
}

// ips = inches per second
inline constexpr double ips_to_rpm(double ips, double wheel_diameter, double gear_ratio = 1.0) {
    double circumference = PI * wheel_diameter;
    return (ips / circumference) * 60.0 / gear_ratio;
}

// polar <-> cartesian, results go into the out params

inline void cartesian_to_polar(double x, double y, double& out_r, double& out_theta) {
    out_r = std::hypot(x, y);
    out_theta = std::atan2(y, x);
}

inline void polar_to_cartesian(double r, double theta, double& out_x, double& out_y) {
    out_x = r * std::cos(theta);
    out_y = r * std::sin(theta);
}
}
}
