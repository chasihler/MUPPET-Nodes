#pragma once

#include <Arduino.h>
#include <Adafruit_SSD1327.h>
#include "mission_engine.h"

// -----------------------------------------------------------------------------
// UI Modes (Node 5 local UI state machine)
// -----------------------------------------------------------------------------
enum UiMode : uint8_t
{
  UI_NORMAL = 0,        // STBY screen, telemetry visible
  UI_MENU_MISSION,     // Rotary selects mission
  UI_CONFIRM_ARM,      // Mission selected, waiting for GO press
  UI_SENDING_ARM,      // Sending CAN START, brief transitional screen
  UI_ABORT_SCREEN,     // Abort / fault screen, waiting for reset
  UI_AUTO_SUPPRESSED   // AUTO running, UI locked (no screen updates)
};
// -----------------------------------------------------------------------------
// OLED manager API
// -----------------------------------------------------------------------------

// Initialize OLED manager with the display instance
void oled_init(Adafruit_SSD1327 &display);

// High-level draw entry point used from loop()
//
// abortReason:
//   - nullptr or "" when not aborting
//   - human-readable abort reason string when in UI_ABORT_SCREEN
//
void oled_update(
    RobotMode   mode,
    const char *missionName,
    const char *abortReason,
    float       heading_deg,
    float       roll_deg,
    float       pitch_deg,
    int         rc_percent,
    float       vbat_volts,
    bool        tiltWarn,
    bool        tiltFault,
    UiMode      uiMode,
    uint8_t     menuIndex,
    const char *menuMissionName
);
