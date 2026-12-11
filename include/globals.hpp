#pragma once
#include "main.h"
#include "b_template/subsystem/lift.hpp"
#include "b_template/subsystem/claw.hpp"
#include "b_template/subsystem/toggle.hpp"
#include "b_template/chassis/chassis.hpp"
#include "b_template/chassis/heading_hold.hpp"
#include "b_template/chassis/odom.hpp"


extern pros::Controller master;
extern pros::MotorGroup left_mg;
extern pros::MotorGroup right_mg;
extern pros::Imu imu;

extern pros::Rotation odom_vert;
extern pros::Rotation odom_horiz;
extern b_template::chassis::Odom odometry;

extern b_template::chassis::HeadingHold heading_hold;
extern b_template::subsystem::Lift lift;
extern b_template::subsystem::Claw claw;
extern b_template::subsystem::Toggle toggle;
extern b_template::chassis::Chassis drive_chassis;

