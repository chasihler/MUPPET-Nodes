#pragma once
#include <Arduino.h>
#include <Adafruit_SSD1327.h>
#include "mission_engine.h"   // RobotMode + robotModeStr()

// Simple HUD for 128x128 OLED
inline void muppet_display_draw(
    Adafruit_SSD1327 &d,
    const char       *robotName,
    RobotMode         mode,
    const char       *missionName,
    float             heading_deg,
    float             roll_deg,
    float             pitch_deg,
    int               rc_percent,
    float             vbat_volts,
    bool              peer_ok,
    bool              tiltWarn,
    bool              tiltFault)
{
  d.clearDisplay();
  d.setTextColor(SSD1327_WHITE);

  // --------------------------------------------------
  // Title row: robot name (clamped) + mode
  // --------------------------------------------------
  d.setTextSize(2);
  d.setCursor(0, 0);

  char nameBuf[11];  // 10 chars + null
  if (robotName && robotName[0]) {
    strncpy(nameBuf, robotName, 10);
    nameBuf[10] = '\0';
    d.print(nameBuf);
  } else {
    d.print(F("Robot"));
  }

  d.setTextSize(1);
  d.setCursor(88, 0);
  d.print(robotModeStr(mode));

  // --------------------------------------------------
  // Mission line
  // --------------------------------------------------
  d.setCursor(0, 20);
  d.print(F("Mission: "));
  if (missionName && missionName[0]) {
    d.print(missionName);
  } else {
    d.print(F("-"));
  }

  // --------------------------------------------------
  // Heading + tilt
  // --------------------------------------------------
  d.setCursor(0, 32);
  d.print(F("Hdg: "));
  d.print(heading_deg, 1);
  d.print(F(" deg"));

  d.setCursor(0, 44);
  d.print(F("Roll: "));
  d.print(roll_deg, 1);
  d.print(F("  P: "));
  d.print(pitch_deg, 1);

  // --------------------------------------------------
  // Battery + RC
  // --------------------------------------------------
  d.setCursor(0, 56);
  d.print(F("Vbat: "));
  d.print(vbat_volts, 1);
  d.print(F("V"));

  d.setCursor(0, 68);
  d.print(F("RC: "));
  d.print(rc_percent);
  d.print(F("%"));

  // --------------------------------------------------
  // Status line
  // --------------------------------------------------
  d.setCursor(0, 80);
  if (!peer_ok) {
    d.print(F("PEER LOST"));
  } else if (tiltFault) {
    d.print(F("TILT FAULT"));
  } else if (tiltWarn) {
    d.print(F("Tilt warn"));
  } else {
    d.print(F("OK"));
  }

  d.display();
}
