#pragma once

namespace b_template {
// x = inches right, y = inches forward, theta = degrees clockwise from +y (same as the imu)
struct Pose {
    double x = 0.0;
    double y = 0.0;
    double theta = 0.0;

    Pose() = default;
    Pose(double x, double y, double theta = 0.0);

    double distance_to(const Pose& target) const;
    double heading_to(const Pose& target) const; // 0-360

    // rotates clockwise around the origin
    Pose rotate(double degrees) const;
};
}
