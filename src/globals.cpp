#include "globals.hpp"
#include "config.hpp"

//Controller
pros::Controller master(pros::E_CONTROLLER_MASTER);

//Drivetrain Motor Groups & Sensors
pros::MotorGroup left_mg({-19, -12, -20}, pros::MotorGearset::blue); //-19 is 5.5
pros::MotorGroup right_mg({4, 10, 6}, pros::MotorGearset::blue); //-6 is 5.5
pros::Imu imu(5);

//Odometry: vertical (Y) and horizontal (X) tracking wheels. Started in initialize().
pros::Rotation odom_vert(b_template::config::ODOM_VERT_PORT);
pros::Rotation odom_horiz(b_template::config::ODOM_HORIZ_PORT);
b_template::chassis::odom odometry(odom_vert, odom_horiz, imu,
                                   b_template::config::Y_ODOM_DIAMETER, b_template::config::X_ODOM_DIAMETER,
                                   b_template::config::Y_ODOM_CENTER_OFFSET, b_template::config::X_ODOM_CENTER_OFFSET);

//Subsystems & Chassis Control
HeadingHoldSystem heading_hold;
b_template::subsystem::Lift lift;
b_template::subsystem::Claw claw(13);
b_template::chassis::Chassis drive_chassis(left_mg, right_mg, imu);
