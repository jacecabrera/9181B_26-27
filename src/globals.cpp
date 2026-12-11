#include "globals.hpp"
#include "config.hpp"

//Controller
pros::Controller master(pros::E_CONTROLLER_MASTER);

//Drivetrain Motor Groups & Sensors
namespace ports = b_template::config::ports;
pros::MotorGroup left_mg({ports::DRIVE_LEFT[0], ports::DRIVE_LEFT[1], ports::DRIVE_LEFT[2]},
                         pros::MotorGearset::blue);
pros::MotorGroup right_mg({ports::DRIVE_RIGHT[0], ports::DRIVE_RIGHT[1], ports::DRIVE_RIGHT[2]},
                          pros::MotorGearset::blue);
pros::Imu imu(ports::IMU);

//Odometry: vertical (Y) and horizontal (X) tracking wheels. Started in initialize().
pros::Rotation odom_vert(b_template::config::ODOM_VERT_PORT);
pros::Rotation odom_horiz(b_template::config::ODOM_HORIZ_PORT);
b_template::chassis::odom odometry(odom_vert, odom_horiz, imu,
                                   b_template::config::Y_ODOM_DIAMETER, b_template::config::X_ODOM_DIAMETER,
                                   b_template::config::Y_ODOM_CENTER_OFFSET, b_template::config::X_ODOM_CENTER_OFFSET);

//Subsystems & Chassis Control
HeadingHoldSystem heading_hold;
b_template::subsystem::Lift lift;
b_template::subsystem::Claw claw(ports::CLAW);
b_template::chassis::Chassis drive_chassis(left_mg, right_mg, imu);
