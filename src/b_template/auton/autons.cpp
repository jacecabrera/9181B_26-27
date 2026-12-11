#include "b_template/auton/autons.hpp"
#include "b_template/auton/auton_registry.hpp"
#include "main.h"
#include "globals.hpp"
#include "config.hpp"
#include "b_template/util/tuning.hpp"

// auton reference
//
// drive (all wait until done)
//   drive_chassis.drive_distance(in, {opts})       - negative = backwards
//   drive_chassis.turn_to_angle(deg, {opts})       - absolute heading, short way around
//   drive_chassis.turn_by(deg, {opts})             - relative, + = clockwise
//   drive_chassis.swing_to_angle(deg, side, {opts})
//   drive_chassis.swing_by(deg, side, {opts})      - side is b_template::chassis::Side::Left / Right
//
//   drive opts, in this order: .timeout_ms .max_mv .min_mv .early_exit .heading .cruise_mv
//   turn opts, in this order:  .timeout_ms .max_mv .min_mv .early_exit
//   chaining: set .min_mv and .early_exit to carry speed into the next move,
//   always end a chain with a normal move
//
// lift
//   lift.move_to(deg, timeout_ms, max_rpm)         - waits, deg above the bottom
//   lift.angle()
//
// claw (doesn't wait)
//   claw.spin(power)                               - -127 to 127
//   claw.stop()
//
// toggle
//   toggle.spin(rpm) / toggle.stop()               - doesn't wait, -200 to 200 rpm
//   toggle.spin_for(rpm, ms)                       - waits
//   toggle.spin_rotations(rot, rpm, timeout_ms)    - waits
//
// pros::delay(ms) to pause

void turn_90() {
    drive_chassis.turn_to_angle(90.0);
}
void turn_180() {
    drive_chassis.turn_by(180.0);
}
void turn_360() {
    drive_chassis.turn_by(360.0); // turn_to_angle(360) wouldn't move
}


void run_red_goal_rush() {
}


void run_red_safe_wp() {
    drive_chassis.turn_to_angle(90.0);
    claw.spin(127); pros::delay(400); claw.stop();
}

void run_red_elims() {
}

void run_red_do_nothing() {
    drive_chassis.drive_distance(2, {.timeout_ms = 3000});
    pros::delay(1000);
    lift.move_to(15);
    toggle.spin(-127);
    pros::delay(1000);
    toggle.stop();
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

void run_blue_goal_rush() {
}

void run_blue_safe_wp() {
}

void run_blue_elims() {
}

void run_blue_do_nothing() {
}

void run_skills_full() {
}

void run_skills_half() {
}

void run_skills_speedrun() {
}

void run_selected_auton() {
    switch (selected_auton.routine) {
        case AutonRoutine::Turn90:
            turn_90();
            break;
        case AutonRoutine::Turn180:
            turn_180();
            break;
        case AutonRoutine::Turn360:
            turn_360();
            break;
        case AutonRoutine::RedGoalRush:
            run_red_goal_rush();
            break;
        case AutonRoutine::RedSafeWp:
            run_red_safe_wp();
            break;
        case AutonRoutine::RedElims:
            run_red_elims();
            break;
        case AutonRoutine::RedDoNothing:
            run_red_do_nothing();
            break;

        case AutonRoutine::BlueGoalRush:
            run_blue_goal_rush();
            break;
        case AutonRoutine::BlueSafeWp:
            run_blue_safe_wp();
            break;
        case AutonRoutine::BlueElims:
            run_blue_elims();
            break;
        case AutonRoutine::BlueDoNothing:
            run_blue_do_nothing();
            break;

        case AutonRoutine::SkillsFull:
            run_skills_full();
            break;
        case AutonRoutine::SkillsHalf:
            run_skills_half();
            break;
        case AutonRoutine::SkillsSpeedrun:
            run_skills_speedrun();
            break;

        default:
            break;
    }
}