#pragma once

#include "pros/imu.hpp"
#include "pros/rotation.hpp"
#include "pros/rtos.hpp"
#include "b_template/util/pose.hpp"
#include <atomic>
#include <memory>

namespace b_template {
namespace chassis {

class Odom {
public:
    Odom(pros::Rotation& vert, pros::Rotation& horiz, pros::Imu& imu,
         double vert_diameter, double horiz_diameter,
         double vert_offset, double horiz_offset);
    ~Odom();

    Odom(const Odom&) = delete;
    Odom& operator=(const Odom&) = delete;

    // returns false and prints why if a sensor can't be read
    bool start_task();
    void update();
    Pose get_pose();
    // also sets the imu rotation and heading so turns and odom agree
    void set_pose(double x, double y, double theta_deg);

private:
    void stop_task();

    pros::Rotation& vert_;
    pros::Rotation& horiz_;
    pros::Imu& imu_;

    // vertical wheel offset is + to the right, horizontal wheel offset is + forward
    double vert_d_;
    double horiz_d_;
    double vert_offset_;
    double horiz_offset_;

    Pose current_pose_;
    bool pose_was_set_ = false;

    double prev_vert_pos_ = 0.0;
    double prev_horiz_pos_ = 0.0;
    double prev_theta_ = 0.0;

    pros::Mutex pose_mutex_;
    std::atomic<bool> task_running_{false};
    std::unique_ptr<pros::Task> task_;
};

}
}

