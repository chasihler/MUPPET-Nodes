/* ========================================================================== *
 *  Mobile Unified Platform for Precision Exploration & Tasks
 *  MUPPET_Node5_v1.0a
 *  UI & Accessories Controller – Scooter Platform (Node 5)
 *
 *  This this needs to do... 
 *  Main Purpose
 *  Accept User Input with rotary launcher to Select Mission. The button push Replies with confirmation and sends a CAN message to prepare for mission.
 *  A second button push sends mission + "go" CAN message. 
 *  A long press attempts a system clear to clear alarms like E-Stop/Tilt via CAN messages. 
 *  Twist shows STBY -> PINK, AUTO -> GREEN, E-STOP -> RED, SYSTEM WARNING -> ORANGE, UI Input -> BLUE
 *  If Abort a button push will attempt a system clear/reset (CAN)
 * 
 *  Display:
 *  Mission Menu and displays selected mission
 *  While in STBY Show this telemetry VBat, IMU (node 2), F TOF, R TOF, GPS coords, E-Stop State, WARN State
 *  In AUTO no screen updates 
 *  If ABORT add Abort Reason and wait for button push for RESET 
 *
 *  Roboticist: Charles Ihler – chasihler@gmail.com
 * ========================================================================== */

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>

#include <Adafruit_MCP2515.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1327.h>
#include "SparkFun_Qwiic_Twist_Arduino_Library.h"
#include <SparkFun_Qwiic_Buzzer_Arduino_Library.h>

#include "mission_engine.h"        // must come BEFORE muppet_display.h and oled_manager.h
#include "muppet_types.h"
#include "muppet_display.h"
#include "oled_manager.h"

#include "muppet_core.h"
#include "muppet_can.h"
#include "muppet_can_ids.h"
#include "muppet_version.h"

// -----------------------------------------------------------------------------
// Debug flags
// -----------------------------------------------------------------------------
static bool DBG_CAN      = false;
static bool DBG_CAN_ALL  = false;
static bool DBG_CAN_TX   = false;
static bool DBG_MISC     = true;
static bool DBG_RC       = false;
static bool DBG_TASKS    = false;
static bool DBG_DISTANCE = false;

// -----------------------------------------------------------------------------
// Hardware instances
// -----------------------------------------------------------------------------
#define OLED_CLK   13
#define OLED_MOSI  11
#define OLED_CS    10
#define OLED_DC    8
#define OLED_RESET -1

Adafruit_MCP2515 mcp(PIN_CAN_CS);
Adafruit_SSD1327 display(128, 128, &Wire, OLED_RESET, 1000000);
TWIST            twist;
QwiicBuzzer buzzer;

// -----------------------------------------------------------------------------
// Globals
// -----------------------------------------------------------------------------


float imu_heading_deg = 0.0;
float imu_pitch_deg = 0.0;
float imu_roll_deg = 0.0; 

static UiMode g_uiMode = UI_NORMAL;

int melody[] = {
  SFE_QWIIC_BUZZER_NOTE_C4, 
  SFE_QWIIC_BUZZER_NOTE_G3, 
  SFE_QWIIC_BUZZER_NOTE_G3, 
  SFE_QWIIC_BUZZER_NOTE_A3, 
  SFE_QWIIC_BUZZER_NOTE_G3, 
  SFE_QWIIC_BUZZER_NOTE_REST,  // silence (aka "rest")
  SFE_QWIIC_BUZZER_NOTE_B3, 
  SFE_QWIIC_BUZZER_NOTE_C4
};


// -----------------------------------------------------------------------------
// Gamepad / RC input (from Pi @ ID 0x302)
// -----------------------------------------------------------------------------
struct GamepadState {
  bool     connected;
  uint32_t lastRxMs;

  int8_t   x;
  int8_t   y;
  int8_t   rx;
  int8_t   ry;

  uint8_t  btnA;
  uint8_t  btnB;
  uint8_t  btnX;
  uint8_t  btnY;
};

static GamepadState gp;


// -----------------------------------------------------------------------------
// Mission identifiers (MUST match Node 1)
// -----------------------------------------------------------------------------
// -----------------------------------------------------------------------------
// Mission state (Node 5 local shadow)
// -----------------------------------------------------------------------------
static MissionID currentMission = MISSION_NONE;


static const char *missionNames[MISSION_COUNT] = {
  "None",
  "SBC #1",
  "SBC #2",
  "SBC #3",
  "PopCan",
  "Test",
  "Magellan"
};
// -----------------------------------------------------------------------------
// Unified MissionAbortReason enum (includes extended reasons)
// -----------------------------------------------------------------------------



// Unified abort reasons
enum MissionAbortReason : uint8_t {
  ABORT_UNKNOWN = 0,
  ABORT_STALL,
  ABORT_TIMEOUT,
  ABORT_ESTOP,
  ABORT_IMU_FAULT,
  ABORT_CAN_FAULT,
  ABORT_USER_REQUEST,
  ABORT_TARGET_LOST,
  ABORT_OVERSHOOT,
  ABORT_SENSOR_LOSS,
  ABORT_SUPERVISOR,
  ABORT_COLLISION,
  ABORT_LOW_BATT,
  ABORT_END_OF_MISSION,
  ABORT_HEADING_SANITY,
  ABORT_SENSOR_LOST,
};


// String helper for logging
static const char* abortReasonToStr(MissionAbortReason r) {
  switch (r) {
    case ABORT_STALL:          return "STALL";
    case ABORT_TIMEOUT:        return "TIMEOUT";
    case ABORT_ESTOP:          return "ESTOP";
    case ABORT_IMU_FAULT:      return "IMU_FAULT";
    case ABORT_CAN_FAULT:      return "CAN/MTR_FAULT";
    case ABORT_USER_REQUEST:   return "USER_REQUEST";
    case ABORT_TARGET_LOST:    return "TARGET_LOST";
    case ABORT_OVERSHOOT:      return "OVERSHOOT";
    case ABORT_SENSOR_LOSS:    return "SENSOR_LOSS";
    case ABORT_SUPERVISOR:     return "SUPERVISOR";
    case ABORT_COLLISION:      return "COLLISION";
    case ABORT_LOW_BATT:       return "LOW_BATT";
    case ABORT_END_OF_MISSION: return "END_OF_MISSION";
    case ABORT_HEADING_SANITY: return "HEADING_SANITY";
    case ABORT_UNKNOWN:
    default:                   return "UNKNOWN";
  }
}



static RobotMode g_systemMode = RobotMode::STBY;


// --------------------------------------------------------------
// TELEMETRY WE MIGHT WANT TO SEE
// --------------------------------------------------------------

float    vbat_volts   = 0.0f;

// -----------------------------------------------------------------------------
// TWIST UI
// -----------------------------------------------------------------------------
static bool twist_ok = false;

static constexpr uint8_t TWIST_PINK_R   = 128;
static constexpr uint8_t TWIST_PINK_G   = 25;
static constexpr uint8_t TWIST_PINK_B   = 90;
static constexpr uint8_t TWIST_GREEN_R  = 0;
static constexpr uint8_t TWIST_GREEN_G  = 128;
static constexpr uint8_t TWIST_GREEN_B  = 20;
static constexpr uint8_t TWIST_RED_R    = 200;
static constexpr uint8_t TWIST_RED_G    = 0;
static constexpr uint8_t TWIST_RED_B    = 0;
static constexpr uint8_t TWIST_BLUE_R   = 0;
static constexpr uint8_t TWIST_BLUE_G   = 120;
static constexpr uint8_t TWIST_BLUE_B   = 255;

static uint8_t  menuIndex         = MISSION_SBC1;
static uint32_t uiLastInteraction = 0;

static constexpr uint32_t UI_TIMEOUT_MS   = 5000;
static constexpr uint32_t LONG_PRESS_MS   = 2000;

static uint32_t buttonPressStartMs = 0;
static bool     buttonRearmNeeded  = false;

static uint32_t sendingArmStartMs = 0;
static constexpr uint32_t SENDING_ARM_MS = 800;   // feels good on real hardware

// Twist LED cached color
static uint8_t twist_last_r = 0;
static uint8_t twist_last_g = 0;
static uint8_t twist_last_b = 0;

// -----------------------------------------------------------------------------
// LED heartbeat / CAN flash
// -----------------------------------------------------------------------------
static bool     ledRxOn  = false;
static bool     ledTxOn  = false;
static uint32_t ledRxOff = 0;
static uint32_t ledTxOff = 0;

static constexpr uint32_t LED_RX_MS = 20;
static constexpr uint32_t LED_TX_MS = 60;

  // ------------------------------------------------------------
  // Melody
  // ------------------------------------------------------------

static uint8_t  bootToneIndex = 0;
static uint32_t bootToneUntilMs = 0;
static bool     bootMelodyActive = false;

static const int bootMelody[] = {
  SFE_QWIIC_BUZZER_NOTE_C4,
  SFE_QWIIC_BUZZER_NOTE_E4,
  SFE_QWIIC_BUZZER_NOTE_G4,
  SFE_QWIIC_BUZZER_NOTE_C5
};

static const uint16_t bootDurations[] = {
  120, 120, 120, 240
};

static constexpr uint8_t BOOT_MELODY_LEN = 4;

enum SafetyState : uint8_t
{
  // ------------------------------------------------------------
  // Nominal
  // ------------------------------------------------------------
  SAFE_OK = 0,                 // Fully operational

  // ------------------------------------------------------------
  // Soft Stops (recoverable, non-latching)
  // ------------------------------------------------------------
  SAFE_ABORT,                  // Mission-level abort (planner or operator)
  SAFE_REMOTE_ABORT,           // Abort from Pi / supervisor
  SAFE_WATCHDOG_ABORT,         // Internal watchdog / loop stall

  // ------------------------------------------------------------
  // Hard Stops (latching until reset)
  // ------------------------------------------------------------
  SAFE_ESTOP,                  // Physical or remote E-Stop
  SAFE_TILT_FAULT,             // IMU tilt hazard exceeded
  SAFE_BROWNOUT,               // VBAT below safe drive threshold
  SAFE_OVERCURRENT,            // Motor / ODrive current fault

  // ------------------------------------------------------------
  // Sensor Integrity / Health
  // ------------------------------------------------------------
  SAFE_IMU_FAULT,              // IMU missing, stale, or invalid
  SAFE_LIDAR_FAULT,            // LiDAR offline / unhealthy
  SAFE_RANGE_FAULT,            // Critical proximity sensor fault
  SAFE_ENCODER_FAULT,          // Wheel encoder invalid

  // ------------------------------------------------------------
  // System Integrity
  // ------------------------------------------------------------
  SAFE_CAN_FAULT,              // CAN bus unhealthy or peers missing
  SAFE_NODE_FAULT,             // Required node missing (Node2/3/4/etc)
  SAFE_CONFIG_FAULT,           // Invalid robot config / parameters
  SAFE_INTERNAL_FAULT,         // Catch-all: assert, heap, logic violation

  // ------------------------------------------------------------
  // Transitional / Informational
  // ------------------------------------------------------------
  SAFE_RESETTING,              // Reset sequence in progress
  SAFE_SUPPRESSED              // Intentionally suppressed (AUTO, UI lockout)
};

static SafetyState safetyState    = SAFE_OK;

// -----------------------------------------------------------------------------
// Small helpers / missionAbort
// -----------------------------------------------------------------------------
inline void ledFlashRx() {
  ledRxOn  = true;
  ledRxOff = millis() + LED_RX_MS;
  digitalWrite(LED_BUILTIN, HIGH);
}

inline void ledFlashTx() {
  ledTxOn  = true;
  ledTxOff = millis() + LED_TX_MS;
  digitalWrite(LED_BUILTIN, HIGH);
}

static void ledUpdate() {
  uint32_t now = millis();
  if (ledRxOn && now >= ledRxOff) {
    ledRxOn = false;
    if (!ledTxOn) digitalWrite(LED_BUILTIN, LOW);
  }
  if (ledTxOn && now >= ledTxOff) {
    ledTxOn = false;
    if (!ledRxOn) digitalWrite(LED_BUILTIN, LOW);
  }
}


static void runBootMelody()
{
  if (!bootMelodyActive) return;

  uint32_t now = millis();
  if (now < bootToneUntilMs) return;

  if (bootToneIndex >= BOOT_MELODY_LEN) {
    bootMelodyActive = false;
    return;
  }

  buzzer.configureBuzzer(
      bootMelody[bootToneIndex],
      bootDurations[bootToneIndex],
      SFE_QWIIC_BUZZER_VOLUME_MAX
  );
  buzzer.on();

  bootToneUntilMs = now + bootDurations[bootToneIndex] + 20;
  bootToneIndex++;
}

// ------------------------------------------------------------
// CAN buzzer tone patterns (non-blocking)
// ------------------------------------------------------------

struct ToneStep {
  int freq;
  uint16_t dur;
};

static const ToneStep tonePatterns[][4] = {
  // 0 = ACK: double beep
  { {880,80}, {0,60}, {880,80}, {0,0} },

  // 1 = Warning
  { {440,300}, {0,0}, {0,0}, {0,0} },

  // 2 = Critical: three short high beeps
  { {2000,100}, {0,50}, {2000,100}, {2000,100} },

  // 3 = Mission start chirp
  { {600,100}, {900,100}, {1200,150}, {0,0} }
};

static uint8_t  activeTone = 255;
static uint8_t  toneStep   = 0;
static uint32_t toneUntil  = 0;


static void runToneEngine()
{
  if (activeTone == 255) return;

  uint32_t now = millis();
  if (now < toneUntil) return;

  const ToneStep &s = tonePatterns[activeTone][toneStep];

  if (s.dur == 0) {
    activeTone = 255;
    return;
  }

  if (s.freq > 0) {
    buzzer.configureBuzzer(s.freq, s.dur, SFE_QWIIC_BUZZER_VOLUME_MAX);
    buzzer.on();
  }

  toneUntil = now + s.dur + 10;
  toneStep++;
}

static void twistSetColor(uint8_t r, uint8_t g, uint8_t b) {
  if (!twist_ok) return;
  if (r == twist_last_r && g == twist_last_g && b == twist_last_b) return;

  twist_last_r = r;
  twist_last_g = g;
  twist_last_b = b;
  twist.setColor(r, g, b);
}

static void updateTwistColor() {
  if (!twist_ok) return;

  if (g_uiMode == UI_SENDING_ARM) {
    twistSetColor(TWIST_BLUE_R, TWIST_BLUE_G, TWIST_BLUE_B);
    return;
  }
  // 1) Tilt fault / FAULT / ESTOP → RED
  if (safetyState == SAFE_TILT_FAULT ||
    g_systemMode == RobotMode::FAULT ||
    g_systemMode == RobotMode::ESTOP) {
    twistSetColor(TWIST_RED_R, TWIST_RED_G, TWIST_RED_B);
    return;
  }

  // 3) AUTO + mission selected → GREEN
  if (false) {
    twistSetColor(TWIST_GREEN_R, TWIST_GREEN_G, TWIST_GREEN_B);
    return;
  }

  // 4) else → PINK
  twistSetColor(TWIST_PINK_R, TWIST_PINK_G, TWIST_PINK_B);
}

static void clearTiltFault() {
  safetyState       = SAFE_OK;
  if (DBG_MISC) Serial.println(F("[SAFETY] Tilt fault cleared"));
}

// ======================================================================
// 1 Hz Publishers: Total Distance Travelled + Mission Target Heading
// ======================================================================
static void publish_1Hz_diagnostics() {
    uint32_t now = millis();

}
// -----------------------------------------------------------------------------
// CAN RX debug (filtered)
// -----------------------------------------------------------------------------
static void filteredCanPrint(uint16_t id, const uint8_t *data, uint8_t len) {
  if (!DBG_CAN_ALL) return;

  switch (id) {
    case 0x29:
    case 0x34:
    case 0x3C:
    case 0x21:
    case 0x408:
    case 0x409:
    case 0x40E:
    case 0x430:
      return;
  }

  Serial.print(F("[CAN RX] id=0x"));
  Serial.print(id, HEX);
  Serial.print(F(" len="));
  Serial.print(len);
  Serial.print(F(" data: "));
  for (uint8_t i = 0; i < len; i++) {
    if (data[i] < 0x10) Serial.print('0');
    Serial.print(data[i], HEX);
    Serial.print(' ');
  }
  Serial.println();
}

static void enterAutoModeFromMission()
{
    g_uiMode = UI_AUTO_SUPPRESSED;
    safetyState = SAFE_OK;
}

// -----------------------------------------------------------------------------
// CAN RX dispatcher
// -----------------------------------------------------------------------------
static void onCanFrame(uint16_t id, const uint8_t *data, uint8_t len) {
  if (DBG_CAN) filteredCanPrint(id, data, len);

  //vBat

  // System reset (clear tilt fault)
  if (id == CAN_SYSTEM_RESET && len >= 1 && data[0] == 0x01) {
    //do something
  }

  // IMU heading (Node2 sends -180..+180 → normalize to 0..360)
  if (id == CAN_IMU_HEADING && len >= 4) {
    imu_heading_deg = le_to_f32(data);

    if (imu_heading_deg < 0.0f) {
      imu_heading_deg += 360.0f;
    } else if (imu_heading_deg >= 360.0f) {
      imu_heading_deg -= 360.0f;
    }
  }

  // IMU tilt
 if (id == CAN_IMU_TILT && len >= 4) {
    int16_t r10 = (int16_t)(data[0] | (data[1] << 8));
    int16_t p10 = (int16_t)(data[2] | (data[3] << 8));

    float roll  = r10 * 0.1f;
    float pitch = p10 * 0.1f;

    // ---------------------------------------------------------
    // IMU mounted upside-down: apply 180° flip correction
    // ---------------------------------------------------------
    // Flip pitch axis
    pitch = -pitch;

    // Add 180° to roll (the flip angle), wrapping back into –180..180
    roll += 180.0f;
    if (roll > 180.0f)  roll -= 360.0f;
    if (roll < -180.0f) roll += 360.0f;

    imu_roll_deg  = roll;
    imu_pitch_deg = pitch;
}

  // System Node

  if (id == CAN_SYSTEM_MODE && len >= 1) {
      RobotMode m = (RobotMode)data[0];
      g_systemMode = m;

      if (DBG_MISC) {
          Serial.print(F("[SYS] Mode → "));
          Serial.println((uint8_t)m);
      }
      return;
  }


  if (id == CAN_BUZZER_COMMAND && len >= 1) {
    uint8_t tone = data[0];
    if (tone < 4) {
        activeTone = tone;
        toneStep = 0;
        toneUntil = 0;

        if (DBG_MISC) {
            Serial.print(F("[BUZZ] Pattern "));
            Serial.println(tone);
        }
    }
    return;
}


  //telemetry

  if (id == CAN_POWER_VBAT && len >= 4) {
      vbat_volts = le_to_f32(data);
      return;
  }
  // Gamepad from Pi (0x302)
  if (id == 0x302 && len == 8) {
    gp.connected = (data[6] == 1);
    gp.lastRxMs  = millis();

    uint16_t bmap = (uint16_t)data[0] | ((uint16_t)data[1] << 8);
    gp.btnA = (bmap & 0x0001) ? 1 : 0;
    gp.btnB = (bmap & 0x0002) ? 1 : 0;
    gp.btnX = (bmap & 0x0004) ? 1 : 0;
    gp.btnY = (bmap & 0x0008) ? 1 : 0;

    gp.x  = (int8_t)data[2];
    gp.y  = (int8_t)data[3];
    gp.rx = (int8_t)data[4];
    gp.ry = (int8_t)data[5];

    if (gp.connected) { 
      if (DBG_RC) Serial.println(F("[GAMEPAD] → RC mode"));
    }
  }

  // E-STOP command from Pi
  if (id == CAN_ESTOP_COMMAND) {

      uint8_t tone = 9;
      //TODO make tone
      ledFlashTx();

      if (DBG_MISC) Serial.println(F("[E-STOP] Emergency stop triggered"));
      return;
  }

  // E-STOP CLEAR from Pi
  if (id == CAN_ESTOP_CLEAR) {
          uint8_t tone = 3;
          ledFlashTx();
          //TODO clear ESTOP play done.. do something?
          if (DBG_MISC) Serial.println(F("[E-STOP] Cleared → STBY"));
    
  }

// ------------------------------------------------------------
// Mission START broadcast (authoritative)
// ------------------------------------------------------------
if (id == CAN_MISSION_START && len >= 1) {
    MissionID mid = (MissionID)data[0];
    currentMission = mid;

    enterAutoModeFromMission();

    if (DBG_MISC) {
        Serial.print(F("[MISSION] START RX → AUTO, mission="));
        Serial.println((uint8_t)mid);
    }
    return;
}

  // ------------------------------------------------------------
  // Mission lifecycle from Node 1
  // ------------------------------------------------------------

  // Mission ACK (Node1 accepted selection / start)
  if (id == CAN_MISSION_ACK && len >= 1) {
      MissionID mid = (MissionID)data[0];
      currentMission = mid;

      if (DBG_MISC) {
          Serial.print(F("[MISSION] ACK "));
          Serial.println(mid);
      }
      return;
  }

  // Mission STATUS (optional – future UI detail)
  if (id == CAN_MISSION_STATUS && len >= 1) {
      // byte0 = mission state (running, paused, etc)
      // leave hook here for future status display
      return;
  }

  // Mission COMPLETE
  if (id == CAN_MISSION_COMPLETE) {
      if (DBG_MISC) Serial.println(F("[MISSION] COMPLETE"));

      currentMission = MISSION_NONE;
      g_uiMode = UI_NORMAL;
      safetyState = SAFE_OK;
      return;
  }

  // Mission FAULT / ABORT
  if (id == CAN_MISSION_FAULT && len >= 1) {
      MissionAbortReason r = (MissionAbortReason)data[0];

      safetyState = SAFE_ABORT;
      g_uiMode = UI_ABORT_SCREEN;

      if (DBG_MISC) {
          Serial.print(F("[MISSION] FAULT "));
          Serial.println(abortReasonToStr(r));
      }
      return;
  }
}

// -----------------------------------------------------------------------------
// CAN RX pump
// -----------------------------------------------------------------------------
static void can_rx_pump() {
  uint16_t id;
  uint8_t  buf[8];
  uint8_t  len = muppet_can_receive(mcp, id, buf, sizeof(buf));
  if (!len) return;

  if (len && id == CAN_NODE_QUERY && !mcp.packetExtended() && !mcp.packetRtr()) {
      uint8_t reply[8];
      if (MuppetVersion::respond(5, buf, len, reply))
          muppet_can_send(mcp, CAN_NODE_REPLY, reply, sizeof reply);
  }
  ledFlashRx();
  onCanFrame(id, buf, len);
}

// -----------------------------------------------------------------------------
// Send mission advisory select 
// CAN_MISSION_SELECT (0x210)
// Payload: [0] = MissionID
// -----------------------------------------------------------------------------
static void sendMissionSelect(MissionID mid)
{
    // Sanity check (defensive, even though enum-bound)
    if (mid >= MISSION_COUNT) return;

    const uint8_t payload[1] = {
        static_cast<uint8_t>(mid)
    };

    muppet_can_send(mcp, CAN_MISSION_SELECT, payload, sizeof(payload));
    ledFlashTx();

    if (DBG_MISC) {
        Serial.print(F("[UI] Mission SELECT → "));
        Serial.println(static_cast<uint8_t>(mid));
    }
}

// -----------------------------------------------------------------------------
// Send mission START (atomic GO)
// CAN_MISSION_START (0x200)
// Payload: [0] = MissionID, [1] = GO (1)
// -----------------------------------------------------------------------------
static void sendMissionStart(MissionID mid)
{
    if (mid >= MISSION_COUNT) return;

    const uint8_t payload[2] = {
        static_cast<uint8_t>(mid),
        1   // GO flag (required by Node 1)
    };

    muppet_can_send(mcp, CAN_MISSION_START, payload, sizeof(payload));
    ledFlashTx();

    if (DBG_MISC) {
        Serial.print(F("[UI] Mission START → "));
        Serial.println(static_cast<uint8_t>(mid));
    }
}


static void doMissionSelect(MissionID mid) {
  sendMissionSelect(mid);
  currentMission = mid; // optional: keep local shadow aligned
}

static void doMissionStart(MissionID mid) {
  sendMissionStart(mid);
}

static void doResetSequence() {
  // CAN_SYSTEM_RESET
  // CAN_ESTOP_CLEAR
  // CAN_TILT_RESET_CMD
}

static bool safetyFaultActive()
{
  switch (safetyState) {
    case SAFE_ABORT:
    case SAFE_REMOTE_ABORT:
    case SAFE_WATCHDOG_ABORT:
    case SAFE_ESTOP:
    case SAFE_TILT_FAULT:
    case SAFE_BROWNOUT:
    case SAFE_OVERCURRENT:
    case SAFE_CAN_FAULT:
    case SAFE_NODE_FAULT:
    case SAFE_INTERNAL_FAULT:
      return true;

    default:
      return false;
  }
}



static void handleTwistButton()
{
  if (!twist_ok) return;

  const uint32_t now = millis();
  const bool pressed = twist.isPressed();

  // ------------------------------------------------------------
  // Rearm logic (force release before next press)
  // ------------------------------------------------------------
  if (buttonRearmNeeded) {
    if (!pressed) {
      buttonRearmNeeded = false;
      buttonPressStartMs = 0;
    }
    return;
  }

  // ------------------------------------------------------------
  // Capture press start
  // ------------------------------------------------------------
  if (pressed && buttonPressStartMs == 0) {
    buttonPressStartMs = now;
    return;
  }

  // ------------------------------------------------------------
  // Button released → classify press
  // ------------------------------------------------------------
  if (!pressed && buttonPressStartMs != 0) {
    const uint32_t duration = now - buttonPressStartMs;
    buttonPressStartMs = 0;

    const bool longPress = (duration >= LONG_PRESS_MS);

    // ============================================================
    // LONG PRESS — SAFETY FIRST, NEVER STARTS MISSIONS
    // ============================================================
    if (longPress) {

      if (safetyFaultActive()) {
        doResetSequence();
        buttonRearmNeeded = true;
        return;
      }

      return;
    }

    // ============================================================
    // SHORT PRESS
    // ============================================================

    // Safety dominates all short presses
    if (safetyFaultActive()) {
      g_uiMode = UI_ABORT_SCREEN;
      return;
    }

    switch (g_uiMode) {

      case UI_NORMAL:
        g_uiMode            = UI_MENU_MISSION;
        menuIndex         = (currentMission > MISSION_NONE)
                              ? currentMission
                              : MISSION_SBC1;
        uiLastInteraction = now;
        break;

      case UI_MENU_MISSION:
        doMissionSelect((MissionID)menuIndex);
        g_uiMode            = UI_CONFIRM_ARM;
        uiLastInteraction = now;
        break;

      case UI_CONFIRM_ARM:
        doMissionStart((MissionID)menuIndex);
        g_uiMode = UI_SENDING_ARM;
        sendingArmStartMs = millis();
        break;
      

      case UI_ABORT_SCREEN:
        doResetSequence();
        break;

      default:
        break;
    }
  }
}


static void updateUiInput()
{
  if (!twist_ok) return;

  const uint32_t now = millis();

  handleTwistButton();

  if (g_uiMode == UI_SENDING_ARM) {
    if (millis() - sendingArmStartMs >= SENDING_ARM_MS) {
      g_uiMode = UI_AUTO_SUPPRESSED;
    }
    return;   // lock out all UI while sending
  }

  if (g_uiMode == UI_MENU_MISSION) {
    int16_t diff = twist.getDiff();
    if (diff != 0) {
      int8_t idx = (int8_t)menuIndex + diff;

      while (idx < (int8_t)MISSION_SBC1)
        idx += (MISSION_COUNT - MISSION_SBC1);
      while (idx >= (int8_t)MISSION_COUNT)
        idx -= (MISSION_COUNT - MISSION_SBC1);

      menuIndex         = (uint8_t)idx;
      uiLastInteraction = now;
    }
  }

  if ((g_uiMode == UI_MENU_MISSION || g_uiMode == UI_CONFIRM_ARM) &&
      (now - uiLastInteraction) > UI_TIMEOUT_MS) {
    g_uiMode = UI_NORMAL;
  }
}



// -----------------------------------------------------------------------------
// Heartbeat TX
// -----------------------------------------------------------------------------
static uint32_t last_hb_tx = 0;

static void txHeartbeat() {
  uint32_t now = millis();
  if (now - last_hb_tx < 500) return;
  last_hb_tx = now;

  uint8_t b[1] = { 0x55 };
  muppet_can_send(mcp, CAN_NODE5_HEARTBEAT, b, 1);
  ledFlashTx();
}

// -----------------------------------------------------------------------------
// SETUP
// -----------------------------------------------------------------------------
void setup() {
  
  delay(6000);
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);
  Wire.begin();
  
  delay(200);
  Serial.print(F("[BOOT] Node5 FW "));
  Serial.print(MuppetVersion::code >> 12);
  Serial.print('.');
  Serial.print((MuppetVersion::code >> 8) & 15);
  Serial.print('.');
  Serial.println(MuppetVersion::code & 255);

  // OLED
  if (!display.begin(0x3D)) {
    Serial.println(F("[OLED] init FAIL"));
  } else {
    display.clearDisplay();
    display.setTextSize(2);
    display.setTextColor(SSD1327_WHITE);
    display.setCursor(5, 0);
    display.print(F("Scooter"));
    display.setCursor(5, 20);
    display.print(F("[Boot]"));
    display.display();
    Serial.println("[OLED] Init");
  }
  oled_init(display);

  // CAN
  if (!muppet_can_begin(mcp)) {
    Serial.println(F("[CAN] init FAIL"));
    while (1) {
      digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
      delay(300);
    }
  }
  Serial.println(F("[CAN] init OK @ 250kbit"));

  // TWIST
  twist_ok = twist.begin();
  if (!twist_ok) {
    Serial.println(F("[TWIST] not detected"));
  } else {
    Serial.println(F("[TWIST] detected"));
  }
    if (buzzer.begin() == false) {
    Serial.println("[BUZZ] Buzzer Failed Init");
  } else {
    Serial.println("[BUZZ] Beep.");
    bootToneIndex     = 0;
    bootToneUntilMs   = 0;
    bootMelodyActive  = true;
  }
  Serial.println(F("[BOOT] complete."));
}

// -----------------------------------------------------------------------------
// LOOP
// -----------------------------------------------------------------------------
void loop() {
  //on first loop.. TODO?
  runBootMelody();
  //
  const RobotMode mode = g_systemMode;
  can_rx_pump();
  ledUpdate();
  updateUiInput();
  updateTwistColor();
  txHeartbeat();
  publish_1Hz_diagnostics();
  runToneEngine();

  const char *menuMissionName = missionNames[menuIndex];

  // -----------------------------------------------------------------------------
// OLED UI update
// -----------------------------------------------------------------------------
oled_update(
      mode,
      (currentMission == MISSION_NONE) ? "" : missionNames[currentMission],
      "",                              // abortReason (future CAN)
      imu_heading_deg,
      imu_roll_deg,
      imu_pitch_deg,
      0,                               // rc_percent
      vbat_volts,
      false,                           // tiltWarn (future)
      (safetyState == SAFE_TILT_FAULT),
      g_uiMode,
      menuIndex,
      missionNames[menuIndex]
  );
}
