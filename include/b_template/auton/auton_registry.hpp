#pragma once

#include <span>

enum class Alliance {
    Red,
    Blue,
    Skills
};

enum class AutonRoutine {
    // test routines
    Turn90,
    Turn180,
    Turn360,
    RedGoalRush,
    RedSafeWp,
    RedElims,
    RedDoNothing,
    
    BlueGoalRush,
    BlueSafeWp,
    BlueElims,
    BlueDoNothing,
    
    SkillsFull,
    SkillsHalf,
    SkillsSpeedrun
};

struct AutonRoutineInfo {
    AutonRoutine routine;
    const char* name;
};

inline constexpr AutonRoutineInfo RED_ROUTINES[] = {
    { AutonRoutine::RedGoalRush, "Red: Goal Rush" },
    { AutonRoutine::RedSafeWp,   "Red: Safe Win Point" },
    { AutonRoutine::RedElims,     "Red: Elims Push" },
    { AutonRoutine::RedDoNothing,"Red: Do Nothing" }
};

inline constexpr AutonRoutineInfo BLUE_ROUTINES[] = {
    { AutonRoutine::BlueGoalRush, "Blue: Goal Rush" },
    { AutonRoutine::BlueSafeWp,   "Blue: Safe Win Point" },
    { AutonRoutine::BlueElims,     "Blue: Elims Push" },
    { AutonRoutine::BlueDoNothing,"Blue: Do Nothing" }
};

inline constexpr AutonRoutineInfo SKILLS_ROUTINES[] = {
    { AutonRoutine::SkillsFull,    "Skills: Full 60s Run" },
    { AutonRoutine::SkillsHalf,    "Skills: Half Route" },
    { AutonRoutine::SkillsSpeedrun,"Skills: Speedrun Route" },
    { AutonRoutine::Turn90,"Skills: Turn 90" },
    { AutonRoutine::Turn180,"Skills: Turn 180" },
    { AutonRoutine::Turn360,"Skills: Turn 360" },
};