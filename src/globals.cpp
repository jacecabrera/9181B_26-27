#include "globals.hpp"

//Controller
pros::Controller master(pros::E_CONTROLLER_MASTER);

//Drivetrain Motor Groups & Sensors
pros::MotorGroup left_mg({-19, -16, -20}, pros::MotorGearset::blue); //-19 is 5.5
pros::MotorGroup right_mg({4, 10, 6}, pros::MotorGearset::blue); //-6 is 5.5
pros::Imu imu(2);

//Subsystems & Chassis Control
HeadingHoldSystem heading_hold;
b_template::subsystem::Lift lift;
b_template::subsystem::Claw claw(20);
b_template::chassis::Chassis drive_chassis(left_mg, right_mg, imu);

