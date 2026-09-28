#pragma once
#include <Arduino.h>
#include "muppet_core.h"

// ============================================================================
// Optional UI hook (implemented by Node firmware)
// ============================================================================
void uiNotifyStateChange();   // ← declaration ONLY

// ============================================================================
// Robot operating mode enum
// ============================================================================
enum class RobotMode : uint8_t {
    BOOT = 0,
    STBY,
    WAIT,
    RC,
    AUTO,
    FAULT,
    ESTOP
};

// ============================================================================
// RobotMode state
// ============================================================================
static RobotMode g_robotMode = RobotMode::BOOT;

// ============================================================================
// Inline helpers
// ============================================================================
inline void robotSetMode(RobotMode m)
{
    g_robotMode = m;
    robotInAutoMode = (m == RobotMode::AUTO);
}

inline RobotMode robotMode() {
    return g_robotMode;
}

inline bool robotModeIs(RobotMode m) {
    return (g_robotMode == m);
}

inline bool robotIsFaulted() {
    return (g_robotMode == RobotMode::FAULT ||
            g_robotMode == RobotMode::ESTOP);
}

// ============================================================================
// Human-readable RobotMode
// ============================================================================
inline const char* robotModeStr(RobotMode m)
{
    switch (m) {
      case RobotMode::BOOT:  return "BOOT";
      case RobotMode::STBY:  return "STBY";
      case RobotMode::WAIT:  return "WAIT";
      case RobotMode::RC:    return "RC";
      case RobotMode::AUTO:  return "AUTO";
      case RobotMode::FAULT: return "FAULT";
      case RobotMode::ESTOP: return "ESTOP";
      default:               return "?";
    }
}
