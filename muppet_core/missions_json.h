#pragma once

// Hard-coded JSON-style descriptions of missions
// You can send these over CAN / MQTT or just keep them for docs.

static const char MISSION_BUILD_CH1_JSON[] PROGMEM = R"json(
{
  "id": "BUILD_CH1",
  "version": "2.1",
  "description": "Build Challenge #1: out and back",
  "tasks": [
    { "type": "BUZZER_PATTERN", "pattern": 1, "duration_ms": 0 },
    { "type": "DRIVE_TWIST",    "fwd": 300, "yaw": 0, "duration_ms": 4000,
      "timeout_ms": 7000, "flags": ["BLOCKING", "STEP_HOLD"] },
    { "type": "WAIT_MS",        "duration_ms": 1000,
      "timeout_ms": 3000, "flags": ["BLOCKING", "STEP_HOLD"] },
    { "type": "DRIVE_TWIST",    "fwd": -300, "yaw": 0, "duration_ms": 4000,
      "timeout_ms": 7000, "flags": ["BLOCKING", "STEP_HOLD"] },
    { "type": "DRIVE_STOP" },
    { "type": "BUZZER_PATTERN", "pattern": 2 }
  ]
}
)json";

static const char MISSION_POPCAN_JSON[] PROGMEM = R"json(
{
  "id": "POPCAN",
  "version": "2.1",
  "description": "Approach the can, creep, grab, retreat",
  "tasks": [
    { "type": "BUZZER_PATTERN", "pattern": 3 },
    { "type": "DRIVE_TWIST", "fwd": 250, "yaw": 0, "duration_ms": 3000,
      "timeout_ms": 6000, "flags": ["BLOCKING", "STEP_HOLD"] },
    { "type": "WAIT_MS", "duration_ms": 800, "timeout_ms": 3000,
      "flags": ["BLOCKING"] },
    { "type": "DRIVE_TWIST", "fwd": 50, "yaw": 0, "duration_ms": 4000,
      "timeout_ms": 6000, "flags": ["BLOCKING", "STEP_HOLD"] },
    { "type": "DRIVE_STOP" },
    { "type": "BUZZER_PATTERN", "pattern": 4 }
  ]
}
)json";

static const char MISSION_MAGELLAN_JSON[] PROGMEM = R"json(
{
  "id": "MAGELLAN",
  "version": "2.1",
  "description": "Stub for Magellan: drive forward while higher-level planner steers",
  "tasks": [
    { "type": "BUZZER_PATTERN", "pattern": 5 },
    { "type": "DRIVE_TWIST", "fwd": 400, "yaw": 0, "duration_ms": 10000,
      "timeout_ms": 15000, "flags": ["BLOCKING", "STEP_HOLD"] },
    { "type": "DRIVE_STOP" }
  ]
}
)json";

static const char MISSION_TEST_SHORT_JSON[] PROGMEM = R"json(
{
  "id": "TEST_SHORT",
  "version": "2.1",
  "description": "Short test mission for AUT-STEP debugging",
  "tasks": [
    { "type": "BUZZER_PATTERN", "pattern": 9 },
    { "type": "DRIVE_TWIST", "fwd": 200, "yaw": 0, "duration_ms": 1000,
      "timeout_ms": 3000, "flags": ["BLOCKING", "STEP_HOLD"] },
    { "type": "DRIVE_STOP" }
  ]
}
)json";
