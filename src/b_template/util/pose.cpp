#include "b_template/util/pose.hpp"
#include "b_template/util/math_utils.hpp"
#include <cmath>

namespace b_template {

Pose::Pose(double x, double y, double theta)
    : x(x), y(y), theta(theta) {}

double Pose::distance_to(const Pose& target) const {
    double dx = target.x - this->x;
    double dy = target.y - this->y;
    return std::hypot(dx, dy);
}

double Pose::heading_to(const Pose& target) const {
    // atan2(dx, dy) instead of (dy, dx) since heading is clockwise from +y
    double deg = math::rad_to_deg(std::atan2(target.x - this->x, target.y - this->y));
    return deg < 0.0 ? deg + 360.0 : deg;
}

// normal rotation formulas with the angle flipped since headings go clockwise
Pose Pose::rotate(double degrees) const {
    const double a = math::deg_to_rad(degrees);
    const double c = std::cos(a);
    const double s = std::sin(a);
    return Pose(x * c + y * s, -x * s + y * c, this->theta + degrees);
}
}
