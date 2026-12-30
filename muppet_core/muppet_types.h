#pragma once

#include <stdint.h>

enum class RobotMode : uint8_t {
    BOOT = 0,
    STBY,
    WAIT,
    RC,
    AUTO,
    FAULT,
    ESTOP,
    RC_SELECTED = 7  // disarmed RC reservation; original wire values unchanged
};

enum MissionID : uint8_t {
    MISSION_NONE = 0,
    MISSION_SBC1,
    MISSION_SBC2,
    MISSION_SBC3,
    MISSION_PCC,
    MISSION_TEST,
    MISSION_MAGELLAN,
    MISSION_COUNT
};