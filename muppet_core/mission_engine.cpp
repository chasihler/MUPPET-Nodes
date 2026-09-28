#include "mission_engine.h"

// Single global RobotMode state used by Node 1, OLED, etc.
//RobotMode g_robotMode = RobotMode::BOOT;

// NOTE:
//   All *mission logic* (MissionStep, startMission, missionTick, etc.)
//   now lives locally in MUPPET_Scooter_Main_v0_8i.ino.
//   This file only provides storage for g_robotMode so the inline
//   helpers in mission_engine.h can link correctly.
