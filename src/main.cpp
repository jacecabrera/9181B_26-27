#include "main.h"

#include "b_template/auton/selector.hpp"
#include "b_template/auton/autons.hpp"

#include "globals.hpp"
#include "config.hpp"
#include "b_template/subsystem/lift.hpp"
#include "b_template/chassis/heading_hold.hpp"
#include "b_template/subsystem/claw.hpp"
#include "b_template/util/pid_tuner.hpp"
#include <cstdlib>
#include <algorithm>
#include <cmath>

#include "b_template/subsystem/toggle_mechanism.hpp"
/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */

void initialize() {
    auton_selector_init();               // first, so the screen isn't blank for 2 s
    left_mg.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
    right_mg.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
    claw.init();
    if (!lift.init()) {                  // brake-hold on; robot should start with the lift down
        master.rumble("-.-");
        master.set_text(2, 0, "LIFT NOT DOWN");
    }
    if (imu.reset(true) == PROS_ERR) {   // blocks ~2 s, keep the robot still
        master.rumble("---");
        master.set_text(0, 0, "IMU FAILED");
        std::printf("[init] IMU failed: odometry NOT started\n");
    } else {
        // 5 ms updates so the heading changes every 10 ms loop (heading hold derives its rate
        // from heading changes).
        imu.set_data_rate(5);
        // Waits on the IMU, so only start it once the IMU is known good (a missing IMU reports
        // "calibrating" forever). Prints why if a tracking wheel is missing.
        // Line 0: line 1 is overwritten by the lift readout in driver control.
        if (!odometry.start_task()) master.set_text(0, 0, "ODOM FAILED");
    }
    // drive_distance measures with the vertical tracking wheel (falls back to motors if it fails).
    drive_chassis.set_tracking_wheel(&odom_vert, b_template::config::Y_ODOM_DIAMETER,
                                     b_template::config::Y_ODOM_CENTER_OFFSET);
    // Default is 10 ms, the same as the drive loop, so some loops saw no change and the next
    // saw double: that made the drive's D term noisy. 5 ms is the fastest the sensor allows.
    odom_vert.set_data_rate(5);
    odom_horiz.set_data_rate(5);
}

/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, following either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 */
void disabled() {}
/**
 * Runs after initialize(), and before autonomous when connected to the Field
 * Management System or the VEX Competition Switch. This is intended for
 * competition-specific initialization routines, such as an autonomous selector
 * on the LCD.
 *
 * This task will exit when the robot is enabled and autonomous or opcontrol
 * starts.
 */
void competition_initialize() {}

/**
 * Runs the user autonomous code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the autonomous
 * mode. Alternatively, this function may be called in initialize or opcontrol
 * for non-competition testing purposes.
 *
 * If the robot is disabled or communications is lost, the autonomous task
 * will be stopped. Re-enabling the robot will restart the task, not re-start it
 * from where it left off.
 */
void autonomous() {
    left_mg.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    right_mg.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    // Auton starts at the origin, facing +Y. Sets the IMU heading too, so turn_to_angle()
    // angles are from the auton start pose.
    odometry.set_pose(0.0, 0.0, 0.0);
    run_selected_auton();
    const auto p = odometry.get_pose();
    std::printf("[auton] end pose x %.2f  y %.2f  theta %.1f\n", p.x, p.y, p.theta);

}

/**
 * Runs the operator control code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the operator
 * control mode.
 *
 * If no competition control is connected, this function will run immediately
 * following initialize().
 *
 * If the robot is disabled or communications is lost, the
 * operator control task will be stopped. Re-enabling the robot will restart the
 * task, not resume it from where it left off.
 */
void opcontrol() {
    heading_hold.reset();

    left_mg.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
    right_mg.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);

    while (true) {
        // PID tuner (hold X+B, no field connected). While it is open it owns the D-pad, A/B/X/Y
        // and the controller screen; test moves run inside this call.
        const bool tuning = b_template::tuner::update(master);

        // Slow the drive as the lift rises (100% at the bottom -> DRIVE_SCALE_AT_TOP at the top).
        namespace lc = b_template::config::lift;
        const double lift_frac = lift.angle() / lc::RANGE;   // NaN if the sensor can't be read
        const double drive_scale = std::isnan(lift_frac)
            ? lc::DRIVE_SCALE_AT_TOP
            : 1.0 - (1.0 - lc::DRIVE_SCALE_AT_TOP) * std::clamp(lift_frac, 0.0, 1.0);
        heading_hold.update(master, left_mg, right_mg, imu, drive_scale);

        if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
            claw.spin(127);
        } else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
            claw.spin(-127);
        } else {
            claw.stop();
        }

        static std::uint32_t last_dbg = 0;
        if (!tuning && pros::millis() - last_dbg > 250) {
            last_dbg = pros::millis();
            char buf[40];
            std::snprintf(buf, sizeof buf, "lift %-9.1f", lift.angle());
            master.set_text(1, 0, buf);
        }

        if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
            lift.up();
        } else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
            lift.down();
        } else {
            lift.stop();
        }

        if (!tuning) toggle_update(master);   // Up/Down are the tuner's while it is open
        pros::delay(10);
    }
}