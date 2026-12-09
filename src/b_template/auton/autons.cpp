#include "b_template/auton/autons.hpp"
#include "b_template/auton/auton_registry.hpp"
#include "main.h"
#include "globals.hpp"
#include "config.hpp"

namespace {
using namespace b_template;

utils::PIDF drive_pid() { return utils::PIDF(config::LATERAL_kP, config::LATERAL_kI, config::LATERAL_kD, 0.0, 0.0, 200.0, 2000.0); }
utils::PIDF turn_pid()  { return utils::PIDF(config::ANGULAR_kP, config::ANGULAR_kI, config::ANGULAR_kD, 0.0, 0.0, 15.0, 2000.0); }
}
// --- Red Routine Implementations ---
void turn_90(void) {
    drive_chassis.turn_to_angle(90.0, turn_pid());
}
void turn_180(void) {
    drive_chassis.turn_to_angle(180.0, turn_pid());
}
void turn_360(void) {
    drive_chassis.turn_to_angle(360.0, turn_pid());
}


void run_red_goal_rush(void) {
    pros::delay(1500);
    pros::delay(100);
    claw.spin(127);
    pros::delay(800);
    drive_chassis.drive_distance(-12.1, drive_pid(), 3000);
    claw.stop();
    pros::delay(400);
    pros::delay(150);
    claw.spin(-127); pros::delay(350); claw.stop();
    drive_chassis.drive_distance(28, drive_pid(), 1100);
    drive_chassis.drive_distance(-5, drive_pid(), 1000);
    drive_chassis.drive_distance(10, drive_pid(), 1100);
}


void run_red_safe_wp(void) {
    //drive_chassis.drive_distance(24.0, drive_pid());
    drive_chassis.turn_to_angle(90.0, turn_pid());
    claw.spin(127); pros::delay(400); claw.stop();
}

void run_red_elims(void) {
}

void run_red_do_nothing(void) {
}

// --- Blue Routine Implementations ---
void run_blue_goal_rush(void) {
}

void run_blue_safe_wp(void) {
}

void run_blue_elims(void) {
}

void run_blue_do_nothing(void) {
}

void run_skills_full(void) {
}

void run_skills_half(void) {
}

void run_skills_speedrun(void) {
}

//main selector
void run_selected_auton(void) {
    switch (selected_auton.routine) {
        // Red cases
        case AutonRoutine::TURN_90:
            turn_90();
            break;
        case AutonRoutine::TURN_180:
            turn_180();
            break;
        case AutonRoutine::TURN_360:
            turn_360();
            break;
        case AutonRoutine::RED_GOAL_RUSH:
            run_red_goal_rush();
            break;
        case AutonRoutine::RED_SAFE_WP:
            run_red_safe_wp();
            break;
        case AutonRoutine::RED_ELIMS:
            run_red_elims();
            break;
        case AutonRoutine::RED_DO_NOTHING:
            run_red_do_nothing();
            break;

        // Blue cases
        case AutonRoutine::BLUE_GOAL_RUSH:
            run_blue_goal_rush();
            break;
        case AutonRoutine::BLUE_SAFE_WP:
            run_blue_safe_wp();
            break;
        case AutonRoutine::BLUE_ELIMS:
            run_blue_elims();
            break;
        case AutonRoutine::BLUE_DO_NOTHING:
            run_blue_do_nothing();
            break;

        // Skills cases
        case AutonRoutine::SKILLS_FULL:
            run_skills_full();
            break;
        case AutonRoutine::SKILLS_HALF:
            run_skills_half();
            break;
        case AutonRoutine::SKILLS_SPEEDRUN:
            run_skills_speedrun();
            break;

        default:
            // Fallback safety action if an unassigned state happens
            break;
    }
}