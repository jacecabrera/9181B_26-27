#pragma once
#include "b_template/subsystem/claw.hpp"
#include "b_template/subsystem/lift.hpp"
#include "selector.hpp"

void turn_90();
void turn_180();
void turn_360();

void run_selected_auton();

void run_red_goal_rush();
void run_red_safe_wp();
void run_red_elims();
void run_red_do_nothing();

void run_blue_goal_rush();
void run_blue_safe_wp();
void run_blue_elims();
void run_blue_do_nothing();

void run_skills_full();
void run_skills_half();
void run_skills_speedrun();