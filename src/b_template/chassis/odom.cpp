#include "b_template/chassis/odom.hpp"

#include "pros/error.h"

#include <cmath>
#include <cstdint>
#include <cstdio>

namespace b_template {
namespace chassis {

namespace {
constexpr double PI = 3.14159265358979323846;

double to_rad(double degrees) {
    return degrees * PI / 180.0;
}

//Locks mutex and guarantees that locks are always safely released even when code returns early
//Prevents deadlocks and robot freezes
class MutexGuard {
public:
    explicit MutexGuard(pros::Mutex& mutex) : mutex_(mutex) {
        mutex_.take();
    }

    ~MutexGuard() {
        mutex_.give();
    }

    MutexGuard(const MutexGuard&) = delete;
    MutexGuard& operator=(const MutexGuard&) = delete;

  private:
    pros::Mutex& mutex_;
};

bool read_wheel_inches(pros::Rotation& rotation, double diameter,
                       double& inches_out) {
    const std::int32_t raw = rotation.get_position();
    if (raw == PROS_ERR) {
        return false;
    }

    // Rotation sensor positions are in centidegrees.
    inches_out = (static_cast<double>(raw) / 100.0 / 360.0) * PI * diameter;
    return std::isfinite(inches_out);
}

bool valid_imu_reading(double degrees) {
    return std::isfinite(degrees) && degrees != PROS_ERR_F;
}
} // namespace

odom::odom(pros::Rotation& vert, pros::Rotation& horiz, pros::Imu& imu,
           double vert_diameter, double horiz_diameter,
           double vert_offset, double horiz_offset)
    : vert_(vert),
      horiz_(horiz),
      imu_(imu),
      vert_d_(vert_diameter),
      horiz_d_(horiz_diameter),
      vert_offset_(vert_offset),
      horiz_offset_(horiz_offset) {}

odom::~odom() {
    stop_task();
}

void odom::stop_task() {
    task_running_.store(false);

    // Let the loop finish its current update before the odom object is destroyed.
    if (task_) {
        task_->join();
        task_.reset();
    }
}

bool odom::start_task() {
    while (imu_.is_calibrating()) {
        pros::delay(10);
    }

    MutexGuard lock(pose_mutex_);

    if (task_) {
        return true;
    }

    if (!std::isfinite(vert_d_) || !std::isfinite(horiz_d_) ||
        vert_d_ <= 0.0 || horiz_d_ <= 0.0 ||
        !std::isfinite(vert_offset_) || !std::isfinite(horiz_offset_)) {
        std::printf("[odom] NOT started: bad wheel diameter/offset in config\n");
        return false;
    }

    if (vert_.reset_position() == PROS_ERR) {
        std::printf("[odom] NOT started: vertical tracking wheel (port %d) not readable\n", vert_.get_port());
        return false;
    }
    if (horiz_.reset_position() == PROS_ERR) {
        std::printf("[odom] NOT started: horizontal tracking wheel (port %d) not readable\n", horiz_.get_port());
        return false;
    }

    const double heading_deg = imu_.get_rotation();
    if (!valid_imu_reading(heading_deg)) {
        std::printf("[odom] NOT started: IMU not readable\n");
        return false;
    }

    if (!pose_was_set_) {
        current_pose_.theta = heading_deg;
    }

    prev_vert_pos_ = 0.0;
    prev_horiz_pos_ = 0.0;
    prev_theta_ = to_rad(heading_deg);

    task_running_.store(true);
    task_ = std::make_unique<pros::Task>([this] {
        while (task_running_.load()) {
            update();
            pros::delay(10);
        }
    });
    return true;
}

void odom::update() {
    MutexGuard lock(pose_mutex_);

    double vert_inches = 0.0;
    double horiz_inches = 0.0;
    if (!read_wheel_inches(vert_, vert_d_, vert_inches) ||
        !read_wheel_inches(horiz_, horiz_d_, horiz_inches)) {
        return;
    }

    const double heading_deg = imu_.get_rotation();
    if (!valid_imu_reading(heading_deg)) {
        return;
    }

    const double theta = to_rad(heading_deg);
    const double d_vert = vert_inches - prev_vert_pos_;
    const double d_horiz = horiz_inches - prev_horiz_pos_;
    const double d_theta = theta - prev_theta_;

    prev_vert_pos_ = vert_inches;
    prev_horiz_pos_ = horiz_inches;
    prev_theta_ = theta;

    double local_x = 0.0;
    double local_y = 0.0;

    if (std::fabs(d_theta) < 1e-6) {
        local_x = d_horiz;
        local_y = d_vert;
    } else {
        const double chord = 2.0 * std::sin(d_theta / 2.0);

        // For clockwise-positive turns, the horizontal wheel's forward
        // position contributes +offset*d_theta to its travel; subtract it
        // to recover center motion. The vertical wheel's rightward position
        // contributes -offset*d_theta; add it back to recover center motion.
        local_x = chord * (d_horiz / d_theta - horiz_offset_);
        local_y = chord * (d_vert / d_theta + vert_offset_);
    }

    // Local X is right and local Y is forward; heading is clockwise from +Y.
    const double avg_heading = theta - d_theta / 2.0;
    current_pose_.x += local_y * std::sin(avg_heading)
                     + local_x * std::cos(avg_heading);
    current_pose_.y += local_y * std::cos(avg_heading)
                     - local_x * std::sin(avg_heading);
    current_pose_.theta = heading_deg;
}

pose odom::get_pose() {
    MutexGuard lock(pose_mutex_);
    return current_pose_;
}

void odom::set_pose(double x, double y, double theta_deg) {
    if (!std::isfinite(x) || !std::isfinite(y) ||
        !std::isfinite(theta_deg)) {
        return;
    }

    MutexGuard lock(pose_mutex_);

    // Turns use get_heading() and odometry uses get_rotation(): the IMU keeps a separate
    // offset for each, so set both or they disagree.
    const double heading = std::fmod(std::fmod(theta_deg, 360.0) + 360.0, 360.0);
    if (imu_.set_rotation(theta_deg) == PROS_ERR || imu_.set_heading(heading) == PROS_ERR) {
        std::printf("[odom] set_pose: IMU write failed, pose unchanged\n");
        return;
    }

    current_pose_.x = x;
    current_pose_.y = y;
    current_pose_.theta = theta_deg;
    pose_was_set_ = true;
    prev_theta_ = to_rad(theta_deg);
  }
 } // namespace chassis
} // namespace b_template