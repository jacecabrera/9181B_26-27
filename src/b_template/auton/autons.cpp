#include "b_template/auton/autons.hpp"
#include "b_template/auton/auton_registry.hpp"
#include "main.h"
#include "globals.hpp"
#include "config.hpp"
#include "b_template/util/tuning.hpp"
#include "b_template/subsystem/toggle_mechanism.hpp"

// Moves use the live gains (config.hpp defaults, or whatever the PID tuner last set).
// Options go in braces, in the order DriveOptions / TurnOptions declares them:
//   drive_chassis.drive_distance(24);                                    // defaults
//   drive_chassis.drive_distance(24, {.timeout_ms = 2000, .max_mv = 8000});
//   drive_chassis.turn_to_angle(90, {.min_mv = 4000, .early_exit = 5});  // chain into the next move
//   drive_chassis.swing_to_angle(45, b_template::chassis::Side::Left);
//   drive_chassis.turn_by(-135);    // relative turn, any size, direction as given
// End every chain with a normal (non-early-exit) move, or the robot keeps driving.
// --- Red Routine Implementations ---
void turn_90(void) {
    drive_chassis.turn_to_angle(90.0);
}
void turn_180(void) {
    drive_chassis.turn_by(180.0);    // relative: always clockwise
}
void turn_360(void) {
    drive_chassis.turn_by(360.0);    // a full turn (turn_to_angle(360) would not move)
}


void run_red_goal_rush(void) {
}


void run_red_safe_wp(void) {
    //drive_chassis.drive_distance(24.0);
    drive_chassis.turn_to_angle(90.0);
    claw.spin(127); pros::delay(400); claw.stop();
}

void run_red_elims(void) {
}

void run_red_do_nothing(void) {
    drive_chassis.drive_distance(2, {.timeout_ms = 3000});
    pros::delay(1000);
    lift.move_to(15);
    toggle_spin(-127);
    pros::delay(1000);
    toggle_stop();
    lift.move_to(25);
    drive_chassis.drive_distance(14, {.timeout_ms = 3000});
    drive_chassis.turn_to_angle(90.0);
    drive_chassis.drive_distance(12, {.timeout_ms = 3000});
    pros::delay(100);
    lift.move_to(0);
    claw.spin(-127);
    pros::delay(100);
    drive_chassis.drive_distance(-15, {.timeout_ms = 3000});
    claw.stop();
    drive_chassis.turn_to_angle(40.0);
    claw.spin(127);
    drive_chassis.drive_distance(13, {.timeout_ms = 2000, .min_mv = 8000, .early_exit = 1});
    drive_chassis.drive_distance(14,  {.timeout_ms = 1500, .max_mv = 2000});
    claw.stop();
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