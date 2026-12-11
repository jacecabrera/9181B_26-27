#pragma once

#include "auton_registry.hpp"

struct AutonConfig {
    Alliance alliance;
    AutonRoutine routine;
};

extern AutonConfig selected_auton;

void auton_selector_init();