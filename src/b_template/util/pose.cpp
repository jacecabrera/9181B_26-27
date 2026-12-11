#include "b_template/util/pose.hpp"
#include <cmath>

namespace b_template {
    namespace {
        constexpr double PI_ = 3.14159265358979323846;
    }

    Pose::Pose(double x, double y, double theta)
        : x(x), y(y), theta(theta) {}

    double Pose::distance_to(const Pose& target) const {
        //finding differences from current axes to target axis (delta)
        double dx = target.x - this->x;
        double dy = target.y - this->y;
        return std::hypot(dx, dy); //hypot avoids overflow/underflow when squaring
    }

    double Pose::heading_to(const Pose& target) const {
        // atan2(dx, dy) (not dy, dx) because heading is measured clockwise from +y.
        double deg = std::atan2(target.x - this->x, target.y - this->y) * 180.0 / PI_;
        return deg < 0.0 ? deg + 360.0 : deg;
    }

    // Clockwise rotation by a: x' = x cos a + y sin a, y' = -x sin a + y cos a
    // (the unit-circle formulas with the angle negated, since headings turn clockwise).
    Pose Pose::rotate(double degrees) const {
        const double a = degrees * PI_ / 180.0;
        const double c = std::cos(a);
        const double s = std::sin(a);
        return Pose(x * c + y * s, -x * s + y * c, this->theta + degrees);
    }
}
