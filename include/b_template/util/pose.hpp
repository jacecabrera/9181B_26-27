#pragma once

namespace b_template {
    // One pose type for the whole project (odometry uses it too).
    // Field frame: x = inches to the right, y = inches forward (from the auton start),
    // theta = heading in DEGREES, clockwise from +y (same as the IMU heading).
    struct Pose {
        double x = 0.0;
        double y = 0.0;
        double theta = 0.0;

        Pose() = default;
        Pose(double x, double y, double theta = 0.0);

        double distance_to(const Pose& target) const;   // inches
        double heading_to(const Pose& target) const;    // degrees 0-360, clockwise from +y

        // Rotates the point about the origin by `degrees` clockwise and adds it to theta.
        Pose rotate(double degrees) const;
    };
}
