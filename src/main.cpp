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

void initialize() {
    auton_selector_init(); // first so the screen isn't blank during imu calibration
    left_mg.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
    right_mg.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
    claw.init();
    if (!lift.init()) { // start the program with the lift down
        master.rumble("-.-");
        master.set_text(2, 0, "LIFT NOT DOWN");
    }
    if (imu.reset(true) == PROS_ERR) { // takes ~2 s, don't move the robot
        master.rumble("---");
        master.set_text(0, 0, "IMU FAILED");
        std::printf("[init] imu failed, no odom\n");
    } else {
        // heading hold needs a new heading every 10 ms loop
        imu.set_data_rate(5);
        // line 0 because line 1 gets the lift readout in driver
        if (!odometry.start_task()) master.set_text(0, 0, "ODOM FAILED");
    }
    drive_chassis.set_tracking_wheel(&odom_vert, b_template::config::Y_ODOM_DIAMETER,
                                     b_template::config::Y_ODOM_CENTER_OFFSET);
    // at the default 10 ms the readings lined up badly with the drive loop and made d noisy
    odom_vert.set_data_rate(5);
    odom_horiz.set_data_rate(5);
}

void disabled() {}

void competition_initialize() {}

void autonomous() {
    left_mg.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    right_mg.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    // auton starts at (0, 0) facing 0, turn_to_angle headings are from here
    odometry.set_pose(0.0, 0.0, 0.0);
    run_selected_auton();
    const auto p = odometry.get_pose();
    std::printf("[auton] end pose x %.2f  y %.2f  theta %.1f\n", p.x, p.y, p.theta);

}

void opcontrol() {
    heading_hold.reset();

    left_mg.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
    right_mg.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);

    while (true) {
        // hold x+b to open the tuner, it takes over the dpad, buttons and screen while open
        const bool tuning = b_template::tuner::update(master);

        // drive gets slower as the lift goes up so it doesn't tip
        namespace lc = b_template::config::lift;
        const double lift_frac = lift.angle() / lc::RANGE;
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

        if (!tuning) toggle.update(master); // tuner uses up/down
        pros::delay(10);
    }
}
