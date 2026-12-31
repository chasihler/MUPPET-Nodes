/* ========================================================================== *
 *  Mobile Unified Platform for Precision Exploration & Tasks
 *  MUPPET_Node1_v1_3d.ino
 *  Main Controller – MUPPET Platform (Node 1)
 *  MCEN — Mission Control ENgine
 *  Version 1.3d
 *  Gonzo stand build: explicit TEST or fresh armed RC only. No automatic start.
 *  Node 1:
 *    - CAN master (ODrive, Node2 sensors, Pi)
 *    - RC / Gamepad mixer
 *    - Mission Engine (AUTO)
 *    - Safety (tilt fault from Node2 IMU)
 *    - Bumper
 *
 *  RobotMode:
 *    - Defined in mission_engine.h
 *    - Modes: BOOT, STBY, WAIT, RC, AUTO, FAULT, ESTOP, RC_SELECTED
 *
 *  Roboticist: Charles Ihler – chasihler@gmail.com
 * ========================================================================== */

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <Adafruit_MCP2515.h>

#include "mission_types.h"
#include "mission_engine.h"        // must come BEFORE muppet_display.h and oled_manager.h
#include "muppet_core.h"
#include "muppet_can.h"
#include "muppet_can_ids.h"
#include "muppet_safety_status.h"
#include "muppet_version.h"
#include "odrive.h"
#include "drive_polarity.h"
// Pico 2 is the Arduino core target for the Waveshare RP2350-CAN carrier.
// Keep Feather builds on the legacy selection unless overridden build-wide.
#if defined(ARDUINO_RASPBERRY_PI_PICO_2)
#define MCEN_WAVESHARE_CAN 1
#ifndef MUPPET_ROBOT_GONZO
#define MUPPET_ROBOT_GONZO
#endif
#else
#define MCEN_WAVESHARE_CAN 0
#if defined(MUPPET_ROBOT_GONZO)
#error "Select Raspberry Pi Pico 2 for the Gonzo RP2350-CAN build"
#elif !defined(MUPPET_ROBOT_SCOOTER) && !defined(MUPPET_ROBOT_ROBIN) && !defined(MUPPET_ROBOT_ELECTRIC_MAYHEM) && !defined(MUPPET_ROBOT_PEPE)
#define MUPPET_ROBOT_PEPE
#endif
#endif
#include "robots_def.h"
#if MCEN_WAVESHARE_CAN
#include "gonzo_stand_turn.h"
#include "gonzo_drive_guard.h"
#include "gonzo_poll_schedule.h"
#include "gonzo_drive_boot.h"
#include "gonzo_test_range.h"
static GonzoStandTurn::Test standTurn;
static GonzoTestRange::Tracker testRange;
static GonzoTestRange::Pause testRangePause;
static bool rangePauseReportPending=false, rangeHoldReported=false;
static uint8_t speedRecoveryStagePending=0, speedRecoveryDetail=0;

#endif

#if ROBOT_USE_STEPPER
#include "muppet_drive_stepper.h"
static MuppetStepperDrive stepperDrive;
#endif


/*
Local Goal Controller:
Converts robot pose and target position into a continuous local motion intent (heading and speed), without obstacle awareness or safety authority.

Need to work on: Progress detection and recovery semantics

| System              | Determinism | Adaptivity | Map Required | Typical Scope |
| ------------------- | ----------- | ---------- | ------------ | ------------- |
| Waypoint Sequencer  | High        | Low        | Yes/Approx   | Known courses |
| Heuristic Layer     | Medium      | High       | Partial      | Rule-driven   |

*/

//Debugging Code: 



// -----------------------------------------------------------------------------
// Debug flags
// -----------------------------------------------------------------------------
static bool DBG_CAN      = false;
static bool DBG_CAN_ALL  = false;
static bool DBG_CAN_TX   = false;
static bool DBG_MISC     = false;
static bool DBG_RC       = false;
static bool DBG_IMU      = false;
static bool DBG_TASK     = false;
static bool DBG_TASKS    = false;
static bool DBG_ENCODERS = false;
static bool DBG_DISTANCE = false;
static bool DBG_CAN_RX   = false;
static bool DBG_SENSORS  = false;
static bool DBG_MOTION   = false; 
static bool DBG_WALL_FOLLOW = false; 
static bool DBG_MQTT_CMD = false;

// -----------------------------------------------------------------------------
// Hardware instances
// -----------------------------------------------------------------------------


#if MCEN_WAVESHARE_CAN
// https://files.waveshare.com/wiki/RP2350-CAN/RP2350-CAN-Schematic.pdf
// XL2515 compatibility with the installed MCP2515 driver is pending bus tests.
namespace WaveshareCAN {
constexpr uint8_t irq = 8, cs = 9, sck = 10, mosi = 11, miso = 12;
constexpr long crystalHz = 16000000;
}
static_assert(ROBOT_USE_ODRIVE && ROBOT.drive_backend == DriveBackend::ODRIVE);
static_assert(ROBOT.max_speed_rev > 0 && ROBOT.max_speed_rev <= 1.0f);
Adafruit_MCP2515 mcp(WaveshareCAN::cs, &SPI1);
static uint32_t receivedFrames = 0;
#else
Adafruit_MCP2515 mcp(PIN_CAN_CS);

#endif

// uptime in seconds with tenths resolution
static inline float uptime_s_tenths()
{
  return millis() / 1000.0f;
}



struct TaskStats {
    uint32_t min_us;
    uint32_t max_us;
    uint32_t total_us;
    uint32_t count;
};

static TaskStats taskStats[TASK_COUNT];
static uint32_t loop_min_us = UINT32_MAX;
static uint32_t loop_max_us = 0;
static uint32_t loop_total_us = 0;
static uint32_t loop_count = 0;

#define TASK_BEGIN(id) uint32_t __task_start_##id = micros()
#define TASK_END(id) do { \
    uint32_t __dt = micros() - __task_start_##id; \
    TaskStats &s = taskStats[id]; \
    if (s.count == 0 || __dt < s.min_us) s.min_us = __dt; \
    if (__dt > s.max_us) s.max_us = __dt; \
    s.total_us += __dt; \
    s.count++; \
} while (0)


// -----------------------------------------------------------------------------
// IMU
// -----------------------------------------------------------------------------
// IMU freshness
static uint32_t imu_last_ms = 0;
static bool     imu_fresh   = false;

// Timeout (tune as desired)
static constexpr uint32_t IMU_TIMEOUT_MS = 500;

// -----------------------------------------------------------------------------
// ToF → Sentinel aliases (temporary or permanent)
// -----------------------------------------------------------------------------
#define tof_left_mm      ir_left_mm
#define tof_left_valid   ir_left_valid
#define tof_right_mm     ir_right_mm
#define tof_right_valid  ir_right_valid


static uint16_t wallFail_invalid   = 0;
static uint16_t wallFail_tooClose  = 0;
static uint16_t wallFail_tooFar    = 0;
static uint8_t wallTooFarCount = 0;


// -----------------------------------------------------------------------------
// Sentinel: latched "baseline" command at moment of takeover
// -----------------------------------------------------------------------------
static float g_sen_cmd_vL = 0.0f;
static float g_sen_cmd_vR = 0.0f;

// -----------------------------------------------------------------------------
// Mission Step 
// Readability helpers for MissionStep.allowContact
// -----------------------------------------------------------------------------
#define ALLOW_CONTACT   true
#define NO_CONTACT      false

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




// ============================================================================
//  CORE TYPE DEFINITIONS
//  MUST appear before ANY functions (Arduino auto-prototype safe zone)
// ============================================================================

// -----------------------------------------------------------------------------
// RC Arming
// -----------------------------------------------------------------------------
enum class RcArmState : uint8_t {
    DISCONNECTED = 0,
    CONNECTED_UNARMED,
    ARMED
};


// -----------------------------------------------------------------------------
// Mission warnings (soft alerts)
// -----------------------------------------------------------------------------
enum class MissionWarning : uint8_t {
    NONE            = 0,
    FRONT_TOF_STALE = 1 << 0,
    RIGHT_TOF_STALE = 1 << 1,
    LEFT_TOF_STALE  = 1 << 2,
    ODOMETER_WARNING = 1 << 3,
};


// -----------------------------------------------------------------------------
// Motion authority (who is allowed to command motors)
// -----------------------------------------------------------------------------
enum class MotionAuthority : uint8_t {
    NONE = 0,
    RC,
    MISSION,
    SENTINEL,
    ESTOP
};


// -----------------------------------------------------------------------------
// One-shot operations (Mission actions that do not persist)
// -----------------------------------------------------------------------------
enum class OneShotOp : uint8_t {
    OS_NOP = 0,

    OS_IMU_RATE_FAST,
    OS_IMU_RATE_NORMAL,

    OS_BUZZER_PIP,
    OS_BUZZER_SUCCESS,
    OS_BUZZER_ERROR,

    OS_LED_STATUS_OK,
    OS_LED_STATUS_WARN,
    OS_LED_STATUS_ERROR,

    OS_CAN_REQUEST_VBAT,
    OS_CLEAR_TILT_LATCH,
};


// -----------------------------------------------------------------------------
// External motion controller mode
// -----------------------------------------------------------------------------
enum class ExternalMode : uint8_t {
    EXT_NONE = 0,
    EXT_SPEED_HEADING
};


// -----------------------------------------------------------------------------
// Bubble-map cell state
// -----------------------------------------------------------------------------
enum BMCell : uint8_t {
    BM_UNKNOWN  = 0,
    BM_FREE     = 1,
    BM_OCCUPIED = 2,
};


// -----------------------------------------------------------------------------
// Safety state (simplified)
// -----------------------------------------------------------------------------
enum SafetyState {
    SAFE_NORMAL,
    SAFE_WARNING,
    SAFE_TILT_FAULT
};


// -----------------------------------------------------------------------------
// Sentinel phase (what the safety system is doing)
// -----------------------------------------------------------------------------
enum class SentinelPhase : uint8_t {
    IDLE = 0,
    SOFT_LIMIT,
    HARD_STOP,
    BUMPER_STOP
};


// -----------------------------------------------------------------------------
// Sentinel outcome
// -----------------------------------------------------------------------------
enum class SentinelOutcome : uint8_t {
    NONE = 0,
    SOFT_LIMIT,
    HARD_STOP,
    BUMPER_STOP,
    CLEARED
};


// -----------------------------------------------------------------------------
// Sentinel semantic events (CAN_SENTINEL_EVENT)
// -----------------------------------------------------------------------------
enum class SentinelEvent : uint8_t {
    SENTINEL_IDLE        = 0,
    SENTINEL_SOFT_LIMIT  = 1,
    SENTINEL_HARD_STOP   = 2,
    SENTINEL_BUMPER_STOP = 3,

    WALL_LOCK_ACQUIRED   = 10,
    WALL_LOCK_LOST       = 11,
};



// -----------------------------------------------------------------------------
// Optional helper string prototypes (safe now)
// -----------------------------------------------------------------------------
static const char* abortReasonToStr(MissionAbortReason r);
static const char* motionAuthorityToStr(MotionAuthority a);


// ============================================================================
//  END OF TYPE DEFINITIONS — ALL FUNCTIONS MAY FOLLOW
// ============================================================================

// ============================================================================
//  STRUCT
// ============================================================================






struct MissionRuntime {
    const MissionStep *steps;
    uint8_t            index;
    uint32_t           stepStartMs;
    bool               active;
    bool               justStarted;

    uint32_t           startMs;          // NEW
};

// -----------------------------------------------------------------------------
// Mission selection (authoritative, Node 1)
// -----------------------------------------------------------------------------
static MissionID g_selectedMission = MISSION_NONE;


static MissionRuntime g_mission = { nullptr, 0, 0, false, false };

static uint8_t g_lastMissionStepIndex = 0xFF;

static bool mission_allows_sentinel = true;

// -----------------------------------------------------------------------------
// Freshness constants
// -----------------------------------------------------------------------------
static constexpr uint32_t RC_FRESH_MS       = MCEN_WAVESHARE_CAN ? 300 : 750;
static constexpr uint32_t SENTINEL_FRESH_MS = 250; // you can tune; was missing

// -----------------------------------------------------------------------------
// Sentinel refinement 
// -----------------------------------------------------------------------------
static float g_sentinelSteerFilt = 0.0f;

// Tuning knobs for shaping
static constexpr float SENTINEL_STEER_LP_ALPHA = 0.25f;  // 0.0 = frozen, 1.0 = raw
static constexpr float SENTINEL_MIN_SPEED_REV  = 0.05f;  // below this, no steering
static constexpr float SENTINEL_MAX_STEER_REV  = 0.30f;  // absolute clamp

//wheel speed knovs
constexpr float SENTINEL_MAX_SPEED = 1.0f;   // cap at 1.0 (as requested)
constexpr float SENTINEL_BACKUP    = -0.6f;  // gentle reverse
constexpr float SENTINEL_MAX_TURN  = 0.3f;   // never spin


struct MotionIntent
{
    float vL;        // left wheel velocity (rev/s)
    float vR;        // right wheel velocity (rev/s)
    uint32_t ts_ms;  // timestamp when this intent was generated
};

struct SentinelResult;


struct SentinelResult {
    bool done;     // true → return control to mission engine
    float vL;      // left wheel velocity (rev/s)
    float vR;      // right wheel velocity (rev/s)
};


struct IntentDeltaState
{
    bool     active;
    bool     reported;
    uint32_t start_ms;
};

// ============================================================================
//  END OF STRUCT
// ============================================================================



// -----------------------------------------------------------------------------
// Manual prototypes (to block Arduino auto-prototype corruption)
// -----------------------------------------------------------------------------

static void onAuthorityTransition(MotionAuthority from, MotionAuthority to);
static inline void missionSetIntent(float, float);
static inline void driveStop();
static inline void driveSetVelocity(float, float);
static bool sentinelFresh(uint32_t);
static void missionAbort(MissionAbortReason);
static uint32_t selectedAt, headingAt;
static bool faultBeforeStop;
static bool sentinelActive, axesReceived, neutralReleased;
static bool rcAxesNeutral, rcDiagNeutral, rcArmEdge;
static constexpr uint32_t SELECT_MS = 15000;
static constexpr bool ENABLE_RC = MCEN_WAVESHARE_CAN; // both 0x300 and 0x302 must repeat

static void sendMissionStart(MissionID id);
static void sendMissionStepStart(uint8_t stepIdx, const MissionStep &step);
static void sendMissionStepEnd(uint8_t stepIdx, StepEndReason reason);
static void advanceMissionStep(uint32_t now);
static void sendMissionSummary(MissionAbortReason reason);
static void sendMissionFault(MissionAbortReason reason);

static const char* missionActionToStepKey(MissionAction a);

static void sendSentinelEvent(SentinelEvent ev);
static void sendSentinelReasonOnce(SentinelReason reason,
                                   SentinelPhase phase,
                                   uint8_t context);

static void sendIntentDeltaEvent(IntentDeltaEvent ev,
                                 MissionAction action,
                                 uint8_t stepIdx,
                                 uint16_t duration_ms);

static void startMission(MissionID m);


// ============================================================================
//  Globals I had to move.. 
// ============================================================================

static void rcResetIntent();
static void rcResetAccelState();

// ============================================================================
//  End of globals I had to move.. 
// ============================================================================



// -----------------------------------------------------------------------------
// Motion Authority Framework (Phase-2 foundation)
// -----------------------------------------------------------------------------


// Human-readable helper (debug / telemetry)
static const char* motionAuthorityToStr(MotionAuthority a)
{
    switch (a)
    {
        case MotionAuthority::RC:       return "RC";
        case MotionAuthority::MISSION:  return "MISSION";
        case MotionAuthority::SENTINEL: return "SENTINEL";
        case MotionAuthority::ESTOP:    return "ESTOP";
        case MotionAuthority::NONE:
        default:                        return "NONE";
    }
}


static MotionAuthority resolveMotionAuthority(uint32_t now);
static void captureGate(uint8_t site,MissionAbortReason reason,uint32_t now,uint8_t checked,uint8_t result);


// ----------------------------------------------------------------------------
// Motion Intent Sources (populated by subsystems)
// ----------------------------------------------------------------------------

static MotionIntent g_intent_rc       = {0, 0, 0};
static MotionIntent g_intent_mission  = {0, 0, 0};
static MotionIntent g_intent_sentinel = {0, 0, 0};

// -----------------------------------------------------------------------------
// Last commanded motor values (post-backend conversion)
// -----------------------------------------------------------------------------
static float g_cmd_vL = 0.0f;
static float g_cmd_vR = 0.0f;

#if ROBOT_USE_STEPPER
static int16_t g_cmd_stepper_vel  = 0;
static int16_t g_cmd_stepper_turn = 0;
#endif

// ----------------------------------------------------------------------------
// Motion Authority State
// ----------------------------------------------------------------------------

static MotionAuthority g_activeAuthority = MotionAuthority::NONE;
static MotionAuthority g_lastAuthority   = MotionAuthority::NONE;

// Freshness tracking (timestamps only — logic later)
static uint32_t g_last_rc_ms       = 0;
static uint32_t g_last_mission_ms  = 0;
static uint32_t g_last_sentinel_ms = 0;


// -----------------------------------------------------------------------------
// Mission → MotionIntent helper
// -----------------------------------------------------------------------------
static inline void missionSetIntent(float vL, float vR)
{
    g_intent_mission.vL    = vL;
    g_intent_mission.vR    = vR;
    g_intent_mission.ts_ms = millis();
}


// -----------------------------------------------------------------------------
// ToF debug (rate-limited)
// -----------------------------------------------------------------------------
static uint32_t tof_dbg_last_ms = 0;
static constexpr uint32_t TOF_DBG_PERIOD_MS = 500; // 2 Hz


// -----------------------------------------------------------------------------
// RC freshness
//  - Requires both controls and link, independently timed
//  - Requires RC to be ARMED
// -----------------------------------------------------------------------------

static RcArmState g_rcArmState = RcArmState::DISCONNECTED;

static bool rcInputsFresh(uint32_t now)
{
    return ENABLE_RC && axesReceived && gp.connected &&
           now - gp.lastRxMs <= RC_FRESH_MS && now - g_last_rc_ms <= RC_FRESH_MS;
}

static bool rcFresh(uint32_t now)
{
    return g_rcArmState == RcArmState::ARMED && rcInputsFresh(now);
}

static bool rcModeSelected()
{
    return robotModeIs(RobotMode::RC_SELECTED) || robotModeIs(RobotMode::RC);
}


static inline void markRcFresh()
{
    g_last_rc_ms = millis();
}

// Authority change logger
// ----------------------------------------------------------------------------
// -----------------------------------------------------------------------------
// Update active motion authority
//  - Evaluates all freshness conditions
//  - Logs authority transitions with reasons
// -----------------------------------------------------------------------------
// -----------------------------------------------------------------------------
// Update active motion authority
//  - Evaluates all freshness conditions
//  - Logs authority transitions
//  - Logs RC freshness edges (GAIN / LOST)
// -----------------------------------------------------------------------------
static void updateMotionAuthority(uint32_t now_ms)
{
    // ----------------------------------------------------------
    // Track RC freshness edges (diagnostic only)
    // ----------------------------------------------------------
    static bool lastRcFresh = false;
    const bool nowRcFresh  = rcFresh(now_ms);

    if (nowRcFresh != lastRcFresh && DBG_RC)
    {
        Serial.print(F("[RC] freshness "));
        Serial.println(nowRcFresh ? F("GAINED") : F("LOST"));
        lastRcFresh = nowRcFresh;
    }

    // ----------------------------------------------------------
    // Resolve next authority
    // ----------------------------------------------------------
    MotionAuthority next = resolveMotionAuthority(now_ms);

    if (next == g_activeAuthority)
        return;

    // ----------------------------------------------------------
    // Commit authority change
    // ----------------------------------------------------------
    g_lastAuthority   = g_activeAuthority;
    g_activeAuthority = next;
    onAuthorityTransition(g_lastAuthority, next);

    

    // ----------------------------------------------------------
    // Authority transition log
    // ----------------------------------------------------------
    if (DBG_RC || DBG_MISC)
    {
        Serial.print(F("[AUTH] "));
        Serial.print(motionAuthorityToStr(g_lastAuthority));
        Serial.print(F(" → "));
        Serial.print(motionAuthorityToStr(g_activeAuthority));

        Serial.print(F(" | rcFresh="));
        Serial.print(nowRcFresh);

        Serial.print(F(" armed="));
        Serial.print(g_rcArmState == RcArmState::ARMED);

        Serial.print(F(" missionActive="));
        Serial.print(g_mission.active);

        Serial.print(F(" sentinelFresh="));
        Serial.print(sentinelFresh(now_ms));

        Serial.println();
    }
}


// ----------------------------------------------------------------------------
// Authority Freshness
// ----------------------------------------------------------------------------


static bool missionFresh(uint32_t now)
{
    return g_mission.active;
}

static bool sentinelFresh(uint32_t now)
{
    return sentinelActive && (now - g_last_sentinel_ms) < SENTINEL_FRESH_MS;
}


// -----------------------------------------------------------------------------
// Missions
// -----------------------------------------------------------------------------


static const char *missionNames[MISSION_COUNT] = {
  "None",
  "SBC #1",
  "SBC #2",
  "SBC #3",
  "PopCan",
  "Test",
  "Magellan"
};


static MissionID   currentMission     = MISSION_NONE;
static const char *currentMissionName = missionNames[MISSION_NONE];

// Mission v0.2 extra state
static float mission_start_rev = 0.0f;       // for DIST
static float mission_target_rev = 0.0f;
static float mission_target_heading = 0.0f;  // for HEADING (maintained 0–360)
static float g_target_heading = 0.0f;

// 1 Hz CAN publishers
static uint32_t lastDistTotalTx = 0;
static uint32_t lastTargetHeadingTx = 0;

// 0.3
float nav_target_lat  = 0.0f;
float nav_target_long = 0.0f;

// -----------------------------------------------------------------------------
// Front ToF — canonical Sentinel input
// -----------------------------------------------------------------------------
static uint16_t tof_front_mm        = 0;
static bool     tof_front_valid     = false;
static uint32_t tof_front_last_ms   = 0;

// String helper for logging
static const char* abortReasonToStr(MissionAbortReason r) {
  switch (r) {
    case ABORT_STALL:          return "STALL";
    case ABORT_TIMEOUT:        return "TIMEOUT";
    case ABORT_ESTOP:          return "ESTOP";
    case ABORT_IMU_FAULT:      return "IMU_FAULT";
    case ABORT_CAN_FAULT:      return "CAN/MTR_FAULT";
    case ABORT_USER_REQUEST:   return "USER_REQUEST";
    case ABORT_TARGET_LOSS:    return "TARGET_LOST";
    case ABORT_OVERSHOOT:      return "OVERSHOOT";
    case ABORT_SENSOR_LOSS:    return "SENSOR_LOSS";
    case ABORT_VELOCITY_ERROR: return "VELOCITY_ERROR";
    case ABORT_AUTHORITY_ERROR: return "AUTHORITY_ERROR";
    case ABORT_ENCODER_FEEDBACK_LOSS: return "ENCODER_FEEDBACK_LOSS";
    case ABORT_ODOMETRY_ERROR: return "ODOMETRY_ERROR";
    case ABORT_SUPERVISOR:     return "SUPERVISOR";
    case ABORT_COLLISION:      return "COLLISION";
    case ABORT_LOW_BATT:       return "LOW_BATT";
    case ABORT_END_OF_MISSION: return "END_OF_MISSION";
    case ABORT_HEADING_SANITY: return "HEADING_SANITY";
    case ABORT_UNKNOWN:
    default:                   return "UNKNOWN";
  }
}


// -----------------------------------------------------------------------------
// Sentinel hysteresis (wall-follow aware)
// -----------------------------------------------------------------------------
static uint32_t g_sent_block_start_ms = 0;

static constexpr float SENT_WALL_BLOCK_CONF = 0.60f;   // block Sentinel above this
static constexpr float SENT_WALL_ALLOW_CONF = 0.75f;   // allow clear exit
static constexpr uint32_t SENT_BLOCK_HOLD_MS = 120;    // debounce

// Prevent Arduino from auto-generating invalid prototypes
// by providing correct forward declarations ourselves.




static void sentinel_begin(ExternalMode mode, float p1, float p2);
static SentinelResult sentinel_tick();


static inline BMCell bm_getCell(int cx, int cy);
static inline void bm_setCell(int cx, int cy, BMCell value);

// -----------------------------------------------------------------------------
// IMU (from Node2 via CAN)
//  - imu_heading_deg is normalized to 0–360° on RX
// -----------------------------------------------------------------------------
float imu_heading_deg = 0.0f;  // 0–360
float imu_roll_deg    = 0.0f;
float imu_pitch_deg   = 0.0f;

// -----------------------------------------------------------------------------
// Angle helpers
// -----------------------------------------------------------------------------

static inline float angleDiffDeg(float a, float b)
{
    // Returns signed shortest difference a - b in degrees
    float d = a - b;
    while (d > 180.0f)  d -= 360.0f;
    while (d < -180.0f) d += 360.0f;
    return d;
}


// =======================================================
// POSE STATE (Phase-2, IMU-only heading)
// =======================================================
float pose_x_m        = 0.0f;
float pose_y_m        = 0.0f;
float pose_theta_deg  = 0.0f;

// last odom distance used for delta integration
float pose_prev_odom_dist_m = 0.0f;

// 2 Hz timing
uint32_t lastPoseTxMs = 0;

// ============================================================
// BUBBLE MAP (Local Reactive Map) — 41x41 cells, 50mm resolution
// ============================================================
static constexpr int   BM_RES_MM     = 50;          // 50mm per cell
static constexpr float BM_RES_M      = 0.05f;       // meters
static constexpr float BM_RADIUS_M   = 1.0f;        // 1 meter radius
static constexpr int   BM_RADIUS_CELLS = (BM_RADIUS_M / BM_RES_M); // = 20
static constexpr int   BM_SIZE       = BM_RADIUS_CELLS * 2 + 1;     // 41 cells
static constexpr int   BM_CENTER     = BM_RADIUS_CELLS;             // 20 index

// 2-bit occupancy map stored as bytes (4 cells per byte)
static uint8_t bubbleMap[(BM_SIZE * BM_SIZE + 3) / 4];

// ============================================================
// Bubble-Map Obstacle Avoidance Parameters
// ============================================================
static constexpr float AVOID_FRONT_MIN_M      = 0.20f;   // begin slowing below 20cm
static constexpr float AVOID_FRONT_STOP_M     = 0.10f;   // emergency stop zone
static constexpr float AVOID_FRONT_LOOK_M     = 1.00f;   // examine up to 1m forward
static constexpr float AVOID_ARC_WIDTH_M      = 0.40f;   // +/- 20cm sideways
static constexpr float AVOID_STEER_GAIN       = 0.015f;  // steering sensitivity
static constexpr float AVOID_SPEED_MIN_SCALE  = 0.25f;   // slow to 25% near obstacles



// -----------------------------------------------------------------------------
// Wall-follow state (file-scope)
// -----------------------------------------------------------------------------
static uint8_t  wallInvalidCount   = 0;
static uint8_t  wallValidCount     = 0;
static bool     wallLockSent       = false;
static float    desired_wall_mm    = 120.0f; //overridden by step.param2
static constexpr uint32_t WALL_LOST_TIMEOUT_MS = 650;   // how long we tolerate wall invalid before abort/complete
static constexpr uint8_t WALL_VALID_REQUIRED = 3;

// -----------------------------------------------------------------------------
// Wall-follow tuning 
// -----------------------------------------------------------------------------

static constexpr float WALL_ERROR_DEADBAND_MM  = 5.0f;  // ignore tiny error
static constexpr float WALL_FWD_REV          = 0.40f;   // forward cruise speed while wall following
static constexpr float WALL_KP               = 0.004f;  // turn gain (rev/s per mm of wall error)
static constexpr float WALL_MAX_TURN_REV     = 0.20f;   // clamp for turn component (rev/s)

// Wall validity
static constexpr float MIN_WALL_MM = 30.0f;
static constexpr float MAX_WALL_MM = 300.0f;

// ---------------------------------------------------------
// Wall-follow exit & failure semantics
// ---------------------------------------------------------

// Generic "bad wall sample" debounce.
//
// This counter increments when the wall reading is unusable for *any* reason
// (invalid sensor, out-of-range, transient noise, PCA hiccup, etc).
//
// Purpose:
//   - Prevents reacting to single-frame glitches
//   - Allows brief dropouts without exiting wall-follow
//
// IMPORTANT:
//   - This is NOT a semantic wall-end detector
//   - This is NOT a sensor-failure detector
//   - It should never directly decide success vs abort
//
static constexpr uint8_t EXIT_INVALID_THRESHOLD = 6;


// Semantic wall-end confirmation.
//
// This counter increments ONLY when:
//   - The wall sensor is VALID, and
//   - The measured distance is consistently GREATER than MAX_WALL_MM
//
// Purpose:
//   - Confirms that the wall has *actually ended*
//   - Filters ToF noise, corner grazing, and brief range spikes
//
// Usage:
//   - When this reaches the threshold, wall-follow may end SUCCESSFULLY
//     *only* if STEP_FLAG_WALL_END_IS_SUCCESS is set.
//
static constexpr uint8_t WALL_END_CONFIRM_COUNT = 6;   // frames wall must be gone


// Hard sensor failure detection.
//
// This counter increments ONLY when:
//   - The wall sensor itself is INVALID (freshness timeout, I2C failure, etc)
//
// Purpose:
//   - Detects dead, unplugged, or non-recovering sensors
//   - Distinguishes "wall missing" from "sensor broken"
//
// Usage:
//   - When this reaches the threshold, the mission must ABORT
//   - This condition is never considered a success case
//
static constexpr uint8_t WALL_INVALID_ABORT_COUNT = 20;  // ~1s @ 50ms polling


static uint32_t wallLostStartMs = 0;

// -----------------------------------------------------------------------------
// Wall-follow confidence (0.0 – 1.0)
// Read by Sentinel, written by ACT_WALL_FOLLOW only
// -----------------------------------------------------------------------------
float g_wall_follow_confidence = 0.0f;
uint32_t g_wall_follow_last_ms = 0;
bool g_wall_follow_active = false;


// -----------------------------------------------------------------------------
// Wall-follow telemetry sender (only when active)
// -----------------------------------------------------------------------------
static void sendWallFollowTelemetryIfNeeded()
{
    static bool last_active = false;

    // Only send while active, OR once when transitioning inactive
    if (!g_wall_follow_active && !last_active)
        return;

    uint8_t buf[8] = {0};

    // Byte 0: confidence (0–255)
    float conf = constrain(g_wall_follow_confidence, 0.0f, 1.0f);
    buf[0] = (uint8_t)(conf * 255.0f);

    // Byte 1: flags
    // bit 0: wall-follow active
    // bit 1: wall lock acquired
    buf[1] =
        (g_wall_follow_active ? 0x01 : 0x00) |
        (wallLockSent          ? 0x02 : 0x00);

    muppet_can_send(mcp, CAN_WALL_FOLLOW_STATUS, buf, 8);

    last_active = g_wall_follow_active;
}





static inline void bm_clear()
{
    memset(bubbleMap, 0, sizeof(bubbleMap));
}

static inline void bm_setCell(int cx, int cy, BMCell value)
{
    if (cx < 0 || cy < 0 || cx >= BM_SIZE || cy >= BM_SIZE) return;

    int idx = cy * BM_SIZE + cx;
    int byteIndex = idx >> 2;         // idx/4
    int shift     = (idx & 3) * 2;    // (idx%4)*2

    bubbleMap[byteIndex] &= ~(0x3 << shift);
    bubbleMap[byteIndex] |=  ((uint8_t)value << shift);
}

static inline BMCell bm_getCell(int cx, int cy)
{
    if (cx < 0 || cy < 0 || cx >= BM_SIZE || cy >= BM_SIZE) return BM_UNKNOWN;

    int idx = cy * BM_SIZE + cx;
    int byteIndex = idx >> 2;
    int shift     = (idx & 3) * 2;

    return (BMCell)((bubbleMap[byteIndex] >> shift) & 0x3);
}

//-----------------------------------------------------
// ACTUAL VS DELTA SEMANTICS 
//-----------------------------------------------------

static constexpr float INTENT_FWD_MIN       = 0.10f;   // rev/s
static constexpr float ACTUAL_FWD_EPS_MPS   = 0.02f;   // m/s
static constexpr float DRAG_RATIO           = 0.35f;   // actual < 35% of intent
static constexpr uint32_t INTENT_HOLD_MS    = 300;     // debounce

// ----------------------------------------------------
// SIDE IR (GP2Y0E03) from Node2
// ----------------------------------------------------
float ir_left_mm  = -1.0f;
float ir_right_mm = -1.0f;

bool ir_left_valid  = false;
bool ir_right_valid = false;

uint32_t ir_left_last_ms  = 0;
uint32_t ir_right_last_ms = 0;

// invalidate after 500ms (2 missed packets)
static constexpr uint32_t IR_TIMEOUT_MS = 500;


// -----------------------------------------------------------------------------
// Safety
// -----------------------------------------------------------------------------


static SafetyState safetyState    = SAFE_NORMAL;
static bool        tiltFaultLatch = false;

// [ROBOTCFG] Tilt thresholds now come from robot_defs
static const float TILT_WARN_DEG  = ROBOT.tilt_warn_deg;
static const float TILT_FAULT_DEG = ROBOT.tilt_fault_deg;

// system fault bits
static uint8_t          g_systemFaultBits       = 0;
static constexpr uint8_t FAULT_BIT_TILT         = 0x01;
static constexpr uint8_t FAULT_BIT_UNAUTHORIZED_DRIVE = 0x02; // legacy decode/reset only; commissioning latch disabled
static constexpr uint8_t FAULT_BIT_DRIVE_SAFETY = 0x80; // actual movement, active authority discrepancy, or unconfirmed stop
static constexpr uint8_t FAULT_BIT_DRIVE_STARTUP = 0x40;

bool robotInAutoMode = false;

// -----------------------------------------------------------------------------
// ODrive + VBAT
// -----------------------------------------------------------------------------
// [ROBOTCFG] ODRV_MM_PER_TURN moved to ROBOT.mm_per_turn
//static constexpr float ODRV_MM_PER_TURN = 534.4f;  // or 534.0f / 534.5f

float    vbat_volts   = 0.0f;

// Encoder update timing (per-axis)
float    enc1_hz = 0.0f;
float    enc2_hz = 0.0f;

// Reliability threshold (Hz)
static const float    ENC_MIN_HZ      = 5.0f;    // below this = bad
static const uint32_t ENC_TIMEOUT_MS  = 300;     // last update too old
static constexpr uint32_t ENC_WD_TIMEOUT_MS = 500; // verify against loaded bus

// Encoder watchdog arms only after first real motion command
bool enc_wd_armed_after_motion = false;

// --------------------------------------------------------------
// ODOMETRY GLOBALS
// --------------------------------------------------------------

// [ROBOTCFG] Wheelbase comes from ROBOT; no separate mutable global
// float ROBOT_WHEELBASE_M  = 0.286f;

uint32_t lastAvgDistSendMs;

float odom_Ldist_m       = 0.0f;   // Left wheel distance (m)
float odom_Rdist_m       = 0.0f;   // Right wheel distance (m)
float odom_avg_dist_m    = 0.0f;   // Average forward distance (m)

float odom_Lvel_mps      = 0.0f;   // Left wheel velocity (m/s)
float odom_Rvel_mps      = 0.0f;   // Right wheel velocity (m/s)
float odom_fwd_vel_mps   = 0.0f;   // Avg forward speed (m/s)

float odom_rot_vel_dps   = 0.0f;   // Angular velocity (deg/sec)
float odom_heading_from_enc = 0.0f;  // 0–360 odometry heading estimate

uint32_t lastOdomUpdateMs = 0;

static bool precisionApproach = false;

bool b_headingCorrection = true;  // set false to disable heading correction in ACT_DRIVE_DIST

// -----------------------------------------------------------------------------
// vBat, this should move
// -----------------------------------------------------------------------------
void updateVbat()
{
#if ROBOT_USE_STEPPER
    // Pololu Tic reports millivolts
    uint16_t mv = stepperDrive.getBusVoltage();  // mV
    if (mv > 0) {
        vbat_volts = mv * 0.001f;
    }
#else
    // ODrive path (unchanged)
#if MCEN_WAVESHARE_CAN
    vbat_volts = GonzoDrive::voltageAxis == GonzoDrive::port ? busVoltage_L : busVoltage_R;
#else
    vbat_volts = busVoltage_R;
#endif
#endif
}


// -----------------------------------------------------------------------------
// Bumper
// -----------------------------------------------------------------------------
static bool     bumperTriggered       = false;
static bool     bumperPrevState       = false;
static uint32_t lastBumperEvent       = 0;
static constexpr uint32_t BUMPER_DEBOUNCE_MS = 100;

// Gonzo uses dry contacts to GND. Serial1 is unused. Never drive a bumper pin.
#if MCEN_WAVESHARE_CAN
static constexpr uint8_t PIN_BUMPER_LEFT = 0;
static constexpr uint8_t PIN_BUMPER_RIGHT = 1;
#else
static constexpr uint8_t PIN_BUMPER_PWR = 24;
static constexpr uint8_t PIN_BUMPER_IN  = 25;

#endif
static constexpr uint32_t TOF_FRONT_STALE_MS   = 500;   // ms before we ignore ToF
static constexpr uint16_t TOF_FRONT_MIN_VALID  = 50;    // ignore closer nonsense
static constexpr uint16_t TOF_FRONT_MAX_VALID  = 4000;  // beyond this: "no obstacle"

// Collision shaping zones (forward direction)
static constexpr uint16_t TEST_FRONT_CLEARANCE_MM = 150; // stand TEST only
static constexpr uint16_t TOF_SOFT_ZONE_MM     = 300;   // start soft slow-down
static constexpr uint16_t TOF_CREEP_ZONE_MM    = 150;   // contact mode: creep zone
static constexpr uint16_t TOF_HARD_STOP_MM     = 75;   // always hard-stop below this
static constexpr uint16_t TOF_SIDE_BIAS_MM = 150;   // side steering only



// ============================================================
// Sentinel internal phase (lifecycle state machine)
// ============================================================

static SentinelPhase g_sentinelPhase     = SentinelPhase::IDLE;
static SentinelPhase g_lastSentinelPhase = SentinelPhase::IDLE;

// -----------------------------------------------------------------------------
// Sentinel semantic edge tracking
// -----------------------------------------------------------------------------
static SentinelReason g_lastSentinelReason = SentinelReason::NONE;



// -----------------------------------------------------------------------------
// OLED Update (OLED Moved to Node 5, when available)
// -----------------------------------------------------------------------------


// -----------------------------------------------------------------------------
// LED heartbeat / CAN flash
// -----------------------------------------------------------------------------
static bool     ledRxOn  = false;
static bool     ledTxOn  = false;
static uint32_t ledRxOff = 0;
static uint32_t ledTxOff = 0;

static constexpr uint32_t LED_RX_MS = 20;
static constexpr uint32_t LED_TX_MS = 60;

// -----------------------------------------------------------------------------
// Node2 peer supervision
// -----------------------------------------------------------------------------
static uint32_t peer_last_ms = 0;
//static constexpr uint32_t PEER_TIMEOUT_MS = 1000;

// -----------------------------------------------------------------------------
// RC drive mixer (gamepad → ODrive)
// -----------------------------------------------------------------------------
static float cmdL = 0.0f;
static float cmdR = 0.0f;
static uint32_t rc_last_update_ms = 0;

static const float RC_ACCEL_RATE = 1.5f;   // rev/s^2 accel
static const float RC_DECEL_RATE = 6.0f;   // rev/s^2 decel

static float applyDeadband(float v) {
  if (fabsf(v) < 10.0f) return 0.0f;
  return v;
}

// ============================================================
// Stall Detection Globals (v0.9b)
// ============================================================

// --- Thresholds ---
// [ROBOTCFG] Stall thresholds now come from ROBOT
static const float    STALL_CMD_THRESHOLD      = ROBOT.stall_cmd_threshold;
static const float    STALL_VEL_THRESHOLD_MPS  = ROBOT.stall_vel_threshold_mps;
static const uint32_t STALL_DETECT_MS          = ROBOT.stall_detect_ms;

// --- State ---
static uint32_t g_stall_start_ms = 0;      // time stall began
static bool     g_odrive_stalled = false;  // internal stall flag
static bool     g_stall_reported = false;  // ensures CAN event only fires once
static bool     g_stall_latched  = false;  // used by missionAbort(), future logic

// Stall behavior flags for mission steps
static constexpr uint32_t STEPFLAG_STALL_ABORT  = 0x01;
static constexpr uint32_t STEPFLAG_STALL_AVOID  = 0x02;
static constexpr uint32_t STEPFLAG_STALL_IGNORE = 0x04;

// runtime stall state
static bool g_stall_active = false;

// ========================================================
// One-shot operation codes for ACT_ONESHOT
// ========================================================

// ========================================================
// OneShot Tasks
// ========================================================

static void oneshot_setImuRateFast();
static void oneshot_setImuRateNormal();
static void oneshot_buzzerPip();
static void oneshot_buzzerSuccess();
static void oneshot_buzzerError();
static void oneshot_ledStatusOk();
static void oneshot_ledStatusWarn();
static void oneshot_ledStatusError();
static void oneshot_requestVbatOnce();

// Dispatch function: interprets a uint8 code and fires the sub-action.
// Returns true even on unknown codes so the mission always advances.
static bool missionDoOneShot(uint8_t code)
{
    OneShotOp op = static_cast<OneShotOp>(code);

    switch (op)
    {
        case OneShotOp::OS_NOP:
            return true;

        case OneShotOp::OS_IMU_RATE_FAST:
            oneshot_setImuRateFast();
            return true;

        case OneShotOp::OS_IMU_RATE_NORMAL:
            oneshot_setImuRateNormal();
            return true;

        case OneShotOp::OS_BUZZER_PIP:
            oneshot_buzzerPip();
            return true;

        case OneShotOp::OS_BUZZER_SUCCESS:
            oneshot_buzzerSuccess();
            return true;

        case OneShotOp::OS_BUZZER_ERROR:
            oneshot_buzzerError();
            return true;

        case OneShotOp::OS_LED_STATUS_OK:
            oneshot_ledStatusOk();
            return true;

        case OneShotOp::OS_LED_STATUS_WARN:
            oneshot_ledStatusWarn();
            return true;

        case OneShotOp::OS_LED_STATUS_ERROR:
            oneshot_ledStatusError();
            return true;

        case OneShotOp::OS_CAN_REQUEST_VBAT:
            oneshot_requestVbatOnce();
            return true;

        case OneShotOp::OS_CLEAR_TILT_LATCH: return false;

        default:
            Serial.print(F("[MISSION] ACT_ONESHOT: unknown code "));
            Serial.println(code);
            return false;
    }
}


static void sendMissionStepStart(uint8_t stepIdx, const MissionStep &step) {
    // CAN Payload (v1, fixed layout):
    //
    //  [0] step index
    //  [1] MissionAction enum
    //  [2] CollisionMode enum
    //  [3..6] uint32_t start timestamp (ms)
    //
    // Semantic notes:
    //  - step_key is derived downstream from MissionAction
    //  - Strings NEVER travel on CAN
    //  - DLC MUST remain 7 bytes

    uint8_t b[7] = {0};

    const uint32_t now = millis();

    b[0] = stepIdx;
    b[1] = static_cast<uint8_t>(step.action);
    b[2] = static_cast<uint8_t>(step.collisionMode);

    memcpy(&b[3], &now, sizeof(now));

#if DBG_TASKS
    Serial.print(F("[MISSION] STEP_START idx="));
    Serial.print(stepIdx);
    Serial.print(F(" action="));
    Serial.print((int)step.action);
    Serial.print(F(" key="));
    Serial.println(missionActionToStepKey(step.action));
#endif

    muppet_can_send(mcp, CAN_MISSION_STEP_START, b, sizeof(b));
}



static void sendMissionStart(MissionID id) {
    uint8_t b[1] = { static_cast<uint8_t>(id) };
    muppet_can_send(mcp, CAN_MISSION_START, b, 1);
}

static void sendMissionStepEnd(uint8_t stepIdx, StepEndReason reason) {
    // Payload:
    //  [0] step index
    //  [1] end reason
    //  [2..5] elapsed time (ms, uint32)
    uint8_t b[6];

    uint32_t elapsed = millis() - g_mission.stepStartMs;

    b[0] = stepIdx;
    b[1] = static_cast<uint8_t>(reason);

    memcpy(&b[2], &elapsed, sizeof(uint32_t));

    muppet_can_send(mcp, CAN_MISSION_STEP_END, b, sizeof(b));
}

static void advanceMissionStep(uint32_t now)
{
    // The caller owns END. Clear the outgoing intent before advancing.
    missionSetIntent(0, 0);
    mission_allows_sentinel = false;
    // Advance
    g_mission.index++;
    g_mission.stepStartMs = now;
    g_mission.justStarted = true;
}

struct MissionStepRuntime
{
    bool     started;        // START log emitted
    bool     completed;      // END log emitted
    uint32_t startMs;        // millis() when step began
};

static MissionStepRuntime g_stepRT;

static void completeMissionStep(uint32_t now, StepEndReason reason)
{
    if (g_stepRT.completed)
        return;

    g_stepRT.completed = true;

    sendMissionStepEnd(g_mission.index, reason);

    Serial.printf(
        "[MISSION] STEP END   #%u action=%s reason=%u elapsed=%ums\n",
        g_mission.index,
        missionActionToStr(g_mission.steps[g_mission.index].action),
        (uint8_t)reason,
        now - g_stepRT.startMs
    );

    advanceMissionStep(now);

    // Reset runtime state for next step
    memset(&g_stepRT, 0, sizeof(g_stepRT));
}


// Prevent Arduino from generating an invalid prototype
static void updateOdrivePollingForAction(MissionAction action);

static const char* missionActionToStepKey(MissionAction a)
{
    switch (a)
    {
        case MissionAction::ACT_DRIVE_DIST:      return "drive";
        case MissionAction::ACT_TURN_RELATIVE:   return "turn";
        case MissionAction::ACT_TURN_TO_HEADING: return "turn_heading";
        case MissionAction::ACT_WALL_FOLLOW:     return "wf";
        case MissionAction::ACT_WAIT_MS:         return "wait";
        case MissionAction::ACT_STOP:            return "stop";
        case MissionAction::ACT_BUZZER:          return "buzzer";
        case MissionAction::ACT_ONESHOT:          return "oneshot";
        case MissionAction::ACT_NAV_WAYPOINT:    return "nav_wp";
        case MissionAction::ACT_RELOCALIZE:      return "relocalize";
        case MissionAction::ACT_END:              return "end";
        case MissionAction::ACT_MOVE_TO_BUMP:     return "move to bump";
        default:                                  return "unknown";
    }
}

// =====================================================
// Mission Engine v0.2 Globals
// =====================================================
const MissionStep* currentMissionSteps = nullptr;
uint8_t missionStepCount = 0;

uint8_t missionIndex = 0;
bool    missionActive = false;
bool    missionCompleted = false;

unsigned long missionStepStartMs = 0;

// v0.2 needed for relative turning
// mission_target_heading is already declared above (0–360)

// v0.9a motion-profile state
static float mission_lin_vel  = 0.0f;   // forward/reverse rev/s
static float mission_turn_vel = 0.0f;   // turning rev/s


/*
Example: 
static const MissionStep mission_HALL_FOLLOW_TEST[] = {
    // Follow right wall for 2.0 meters at 120 mm offset
    { MissionAction::ACT_WALL_FOLLOW,
      2.0f,       // travel 2m
      120.0f,     // follow RIGHT wall at 120 mm (positive = right)
      0, 0,
      StallPolicy::STALL_ABORT,
      false,
      CollisionMode::COLLISION_SOFT_STOP },

    { MissionAction::ACT_END }
};
*/




// ============================================================
#if MCEN_WAVESHARE_CAN
// Only TEST is selectable on the stand. One encoder-measured motor revolution.
static const MissionStep mission_TEST[] = {
    {MissionAction::ACT_DRIVE_FWD_TIME, GonzoStandTurn::speed, 0, GonzoStandTurn::timeoutMs,
     STEP_FLAG_NONE, StallPolicy::STALL_ABORT, false, CollisionMode::COLLISION_SOFT_STOP},
    {MissionAction::ACT_END, 0, 0, 0, STEP_FLAG_NONE, StallPolicy::STALL_IGNORE,
     false, CollisionMode::COLLISION_NONE}
};
#else
// WALL EDGE + TURN TEST
// Purpose:
//   - Validate wall-follow stability
//   - Detect wall end
//   - Advance 10 cm past edge
//   - Turn 90° RIGHT from starting heading
// ============================================================
static const MissionStep mission_TEST[] = {

    // --------------------------------------------------------
    // Audible start marker
    // --------------------------------------------------------
    {
        MissionAction::ACT_BUZZER,
        1.0f, 0.0f,
        0,
        STEP_FLAG_NONE,
        StallPolicy::STALL_IGNORE,
        false,
        CollisionMode::COLLISION_NONE
    },

    // --------------------------------------------------------
    // Drive forward 50 cm
    // --------------------------------------------------------
    {
        MissionAction::ACT_DRIVE_DIST,
        0.50f,       // +50 cm forward
        1.0f,        // default max speed = 0.0 (and 1.0)
        5000,        // timeout (ms)
        STEP_FLAG_NONE,
        StallPolicy::STALL_ABORT,
        false,
        CollisionMode::COLLISION_SOFT_STOP
    },

    // --------------------------------------------------------
    // Clean stop
    // --------------------------------------------------------
    {
        MissionAction::ACT_STOP,
        0.0f, 0.0f,
        0,
        STEP_FLAG_NONE,
        StallPolicy::STALL_IGNORE,
        false,
        CollisionMode::COLLISION_NONE
    },

    // --------------------------------------------------------
    // Wait 1000 ms
    // --------------------------------------------------------
    {
        MissionAction::ACT_WAIT_MS,
        1000.0f,     // milliseconds
        0.0f,
        0,
        STEP_FLAG_NONE,
        StallPolicy::STALL_IGNORE,
        false,
        CollisionMode::COLLISION_NONE
    },

    // --------------------------------------------------------
    // Drive reverse 50 cm
    // --------------------------------------------------------
    {
        MissionAction::ACT_DRIVE_DIST,
        -0.50f,      // -50 cm reverse
        0.0f,
        5000,        // timeout (ms)
        STEP_FLAG_NONE,
        StallPolicy::STALL_ABORT,
        false,
        CollisionMode::COLLISION_SOFT_STOP
    },

    // --------------------------------------------------------
    // Audible end marker
    // --------------------------------------------------------
    {
        MissionAction::ACT_BUZZER,
        1.0f, 0.0f,
        0,
        STEP_FLAG_NONE,
        StallPolicy::STALL_IGNORE,
        false,
        CollisionMode::COLLISION_NONE
    },

    // --------------------------------------------------------
    // End mission
    // --------------------------------------------------------
    {
        MissionAction::ACT_END,
        0.0f, 0.0f,
        0,
        STEP_FLAG_NONE,
        StallPolicy::STALL_IGNORE,
        false,
        CollisionMode::COLLISION_NONE
    }
};

// ============================================================
#endif
// SBC #2 mission
// Baseline autonomous navigation test
// ============================================================
static const MissionStep mission_SBC2[] = {

    { MissionAction::ACT_BUZZER,
      1.0f, 0.0f,
      0, STEP_FLAG_NONE,
      StallPolicy::STALL_IGNORE,
      false,
      CollisionMode::COLLISION_NONE },

    { MissionAction::ACT_WAIT_MS,
      0.0f, 0.0f,
      1000, STEP_FLAG_NONE,
      StallPolicy::STALL_IGNORE,
      false,
      CollisionMode::COLLISION_NONE },

    { MissionAction::ACT_DRIVE_DIST,
      1.00f, 0.0f,
      0, STEP_FLAG_NONE,
      StallPolicy::STALL_AVOID,
      false,
      CollisionMode::COLLISION_SOFT_STOP },

    { MissionAction::ACT_TURN_RELATIVE,
      90.0f, 0.0f,
      0, STEP_FLAG_NONE,
      StallPolicy::STALL_ABORT,
      false,
      CollisionMode::COLLISION_NONE },

    { MissionAction::ACT_DRIVE_DIST,
      1.00f, 0.0f,
      0, STEP_FLAG_NONE,
      StallPolicy::STALL_AVOID,
      false,
      CollisionMode::COLLISION_SOFT_STOP },

    { MissionAction::ACT_STOP,
      0.0f, 0.0f,
      0, STEP_FLAG_NONE,
      StallPolicy::STALL_IGNORE,
      false,
      CollisionMode::COLLISION_NONE },

    { MissionAction::ACT_END,
      0.0f, 0.0f,
      0, STEP_FLAG_NONE,
      StallPolicy::STALL_IGNORE,
      false,
      CollisionMode::COLLISION_NONE }
};

// ============================================================
// PCC v0.2 — PopCan Challenge
// Wall-follow perimeter search + controlled approach
// ============================================================
static const MissionStep mission_PCC[] = {

    { MissionAction::ACT_BUZZER,
      1.0f, 0.0f,
      0, STEP_FLAG_NONE,
      StallPolicy::STALL_IGNORE,
      false,
      CollisionMode::COLLISION_NONE },

    { MissionAction::ACT_WAIT_MS,
      0.0f, 0.0f,
      1000, STEP_FLAG_NONE,
      StallPolicy::STALL_IGNORE,
      false,
      CollisionMode::COLLISION_NONE },

    { MissionAction::ACT_WALL_FOLLOW,
      3.0f, 120.0f,
      0, STEP_FLAG_NONE,
      StallPolicy::STALL_ABORT,
      false,
      CollisionMode::COLLISION_SOFT_STOP },

    { MissionAction::ACT_STOP,
      0.0f, 0.0f,
      0, STEP_FLAG_NONE,
      StallPolicy::STALL_IGNORE,
      false,
      CollisionMode::COLLISION_NONE },

    { MissionAction::ACT_WAIT_MS,
      0.0f, 0.0f,
      300, STEP_FLAG_NONE,
      StallPolicy::STALL_IGNORE,
      false,
      CollisionMode::COLLISION_NONE },

    { MissionAction::ACT_DRIVE_DIST,
      0.40f, 0.0f,
      0, STEP_FLAG_NONE,
      StallPolicy::STALL_AVOID,
      false,
      CollisionMode::COLLISION_SOFT_STOP },

    { MissionAction::ACT_STOP,
      0.0f, 0.0f,
      0, STEP_FLAG_NONE,
      StallPolicy::STALL_IGNORE,
      false,
      CollisionMode::COLLISION_NONE },

    { MissionAction::ACT_WAIT_MS,
      0.0f, 0.0f,
      500, STEP_FLAG_NONE,
      StallPolicy::STALL_IGNORE,
      false,
      CollisionMode::COLLISION_NONE },

    { MissionAction::ACT_END,
      0.0f, 0.0f,
      0, STEP_FLAG_NONE,
      StallPolicy::STALL_IGNORE,
      false,
      CollisionMode::COLLISION_NONE }
};


// ============================================================
// SBC1 — 15ft Square
// ============================================================

static const MissionStep mission_SBC1[] = {

    { MissionAction::ACT_BUZZER,
      1.0f, 0.0f,
      0, STEP_FLAG_NONE,
      StallPolicy::STALL_IGNORE,
      false,
      CollisionMode::COLLISION_NONE },

    { MissionAction::ACT_WAIT_MS,
      0.0f, 0.0f,
      1000, STEP_FLAG_NONE,
      StallPolicy::STALL_IGNORE,
      false,
      CollisionMode::COLLISION_NONE },

    { MissionAction::ACT_DRIVE_DIST,
      1.0f, 0.0f,
      0, STEP_FLAG_NONE,
      StallPolicy::STALL_ABORT,
      false,
      CollisionMode::COLLISION_SOFT_STOP },

    { MissionAction::ACT_WAIT_MS,
      0.0f, 0.0f,
      200, STEP_FLAG_NONE,
      StallPolicy::STALL_IGNORE,
      false,
      CollisionMode::COLLISION_NONE },

    { MissionAction::ACT_ONESHOT,
      static_cast<float>(OneShotOp::OS_IMU_RATE_FAST), 0.0f,
      0, STEP_FLAG_NONE,
      StallPolicy::STALL_IGNORE,
      false,
      CollisionMode::COLLISION_NONE },

    { MissionAction::ACT_TURN_RELATIVE,
      -90.0f, 0.0f,
      0, STEP_FLAG_NONE,
      StallPolicy::STALL_IGNORE,
      false,
      CollisionMode::COLLISION_NONE },

    { MissionAction::ACT_DRIVE_DIST,
      1.0f, 0.0f,
      0, STEP_FLAG_NONE,
      StallPolicy::STALL_ABORT,
      false,
      CollisionMode::COLLISION_SOFT_STOP },

    { MissionAction::ACT_BUZZER,
      2.0f, 0.0f,
      0, STEP_FLAG_NONE,
      StallPolicy::STALL_IGNORE,
      false,
      CollisionMode::COLLISION_NONE },

    { MissionAction::ACT_END,
      0.0f, 0.0f,
      0, STEP_FLAG_NONE,
      StallPolicy::STALL_IGNORE,
      false,
      CollisionMode::COLLISION_NONE }
};


// ============================================================
// SBC3 — Forward 1m → Turn 180 → Back 1m → Turn 180 → Beep → End
// ============================================================
static const MissionStep mission_SBC3[] = {

    { MissionAction::ACT_BUZZER,
      1.0f, 0.0f,
      0, STEP_FLAG_NONE,
      StallPolicy::STALL_ABORT,
      false,
      CollisionMode::COLLISION_NONE },

    { MissionAction::ACT_WAIT_MS,
      0.0f, 0.0f,
      1000, STEP_FLAG_NONE,
      StallPolicy::STALL_ABORT,
      false,
      CollisionMode::COLLISION_NONE },

    { MissionAction::ACT_DRIVE_DIST,
      3.0f, 0.0f,
      0, STEP_FLAG_NONE,
      StallPolicy::STALL_ABORT,
      false,
      CollisionMode::COLLISION_NONE },

    { MissionAction::ACT_STOP,
      0.0f, 0.0f,
      0, STEP_FLAG_NONE,
      StallPolicy::STALL_ABORT,
      false,
      CollisionMode::COLLISION_NONE },

    { MissionAction::ACT_WAIT_MS,
      0.0f, 0.0f,
      1200, STEP_FLAG_NONE,
      StallPolicy::STALL_IGNORE,
      false,
      CollisionMode::COLLISION_NONE },

    { MissionAction::ACT_TURN_RELATIVE,
      -180.0f, 0.0f,
      0, STEP_FLAG_NONE,
      StallPolicy::STALL_ABORT,
      false,
      CollisionMode::COLLISION_NONE },

    { MissionAction::ACT_DRIVE_DIST,
      3.0f, 0.0f,
      0, STEP_FLAG_NONE,
      StallPolicy::STALL_ABORT,
      false,
      CollisionMode::COLLISION_NONE },

    { MissionAction::ACT_STOP,
      0.0f, 0.0f,
      0, STEP_FLAG_NONE,
      StallPolicy::STALL_ABORT,
      false,
      CollisionMode::COLLISION_NONE },

    { MissionAction::ACT_TURN_RELATIVE,
      -180.0f, 0.0f,
      0, STEP_FLAG_NONE,
      StallPolicy::STALL_ABORT,
      false,
      CollisionMode::COLLISION_NONE },

    { MissionAction::ACT_BUZZER,
      2.0f, 0.0f,
      0, STEP_FLAG_NONE,
      StallPolicy::STALL_ABORT,
      false,
      CollisionMode::COLLISION_NONE },

    { MissionAction::ACT_END,
      0.0f, 0.0f,
      0, STEP_FLAG_NONE,
      StallPolicy::STALL_ABORT,
      false,
      CollisionMode::COLLISION_NONE }
};

static const uint8_t mission_SBC3_LEN =
    sizeof(mission_SBC3) / sizeof(MissionStep);

// ============================================================
// === MISSION_MAGELLAN ===
// Baseline: 3 waypoint navigation with intermediate relocalization
// ============================================================

static const MissionStep mission_MAGELLAN[] = {

    { MissionAction::ACT_BUZZER,
      1.0f, 0.0f,
      0, 0,
      StallPolicy::STALL_IGNORE,
      false,
      CollisionMode::COLLISION_NONE },

    { MissionAction::ACT_WAIT_MS,
      0.0f, 0.0f,
      1500, 0,
      StallPolicy::STALL_IGNORE,
      false,
      CollisionMode::COLLISION_NONE },

    { MissionAction::ACT_DRIVE_DIST,
      0.5f, 0.0f,
      0, 0,
      StallPolicy::STALL_AVOID,
      false,
      CollisionMode::COLLISION_NONE },

    { MissionAction::ACT_STOP,
      0.0f, 0.0f,
      0, 0,
      StallPolicy::STALL_IGNORE,
      false,
      CollisionMode::COLLISION_NONE },

    { MissionAction::ACT_RELOCALIZE,
      0.0f, 0.0f,
      0, 0,
      StallPolicy::STALL_ABORT,
      false,
      CollisionMode::COLLISION_NONE },
    { MissionAction::ACT_NAV_WAYPOINT,
    47.000000f, -122.000000f,
    45000, STEP_FLAG_NONE,
    StallPolicy::STALL_AVOID,
    false,
    CollisionMode::COLLISION_NONE },

    { MissionAction::ACT_NAV_WAYPOINT,
    47.000500f, -122.000300f,
    45000, STEP_FLAG_NONE,
    StallPolicy::STALL_AVOID,
    false,
    CollisionMode::COLLISION_NONE },

    { MissionAction::ACT_NAV_WAYPOINT,
    47.000900f, -122.000900f,
    60000, STEP_FLAG_NONE,
    StallPolicy::STALL_AVOID,
    false,
    CollisionMode::COLLISION_NONE },

    { MissionAction::ACT_STOP,
      0.0f, 0.0f,
      0, 0,
      StallPolicy::STALL_IGNORE,
      false,
      CollisionMode::COLLISION_NONE },

    { MissionAction::ACT_RELOCALIZE,
      0.0f, 0.0f,
      0, 0,
      StallPolicy::STALL_ABORT,
      false,
      CollisionMode::COLLISION_NONE },


    { MissionAction::ACT_STOP,
      0.0f, 0.0f,
      0, 0,
      StallPolicy::STALL_IGNORE,
      false,
      CollisionMode::COLLISION_NONE },

    { MissionAction::ACT_BUZZER,
      4.0f, 0.0f,
      0, 0,
      StallPolicy::STALL_IGNORE,
      false,
      CollisionMode::COLLISION_NONE },

    { MissionAction::ACT_END,
      0.0f, 0.0f,
      0, 0,
      StallPolicy::STALL_IGNORE,
      false,
      CollisionMode::COLLISION_NONE }
};


// Forward decls
/*
static void missionAbort(MissionAbortReason reason);
static const MissionStep* resolveMissionTable(MissionID m, size_t &count);
static void clearTiltFault();
*/

// Mandatory inhibits apply to every motion source. Time comparisons tolerate wrap.
static bool tiltReady(uint32_t now)
{
    return imu_fresh && now - imu_last_ms <= IMU_TIMEOUT_MS &&
           fabsf(imu_roll_deg) < TILT_FAULT_DEG && fabsf(imu_pitch_deg) < TILT_FAULT_DEG;
}

static bool feedbackReady(uint32_t now)
{
#if ROBOT_USE_ODRIVE
    return enc1_valid && enc2_valid && now - enc1_last_ms < ENC_WD_TIMEOUT_MS &&
           now - enc2_last_ms < ENC_WD_TIMEOUT_MS && isfinite(encoderPos_L) &&
           isfinite(encoderPos_R) && isfinite(encoderVel_L) && isfinite(encoderVel_R);
#else
    return true;
#endif
}

static bool rangeReady(uint32_t now)
{
    return tof_front_valid && now - tof_front_last_ms <= TOF_FRONT_STALE_MS &&
           tof_front_mm > TOF_HARD_STOP_MM && tof_front_mm < TOF_FRONT_MAX_VALID;
}

#if MCEN_WAVESHARE_CAN
// CANSimple. Both axes must report fresh, fault-free state. Never clear
// drive errors or re-request closed loop automatically after loss of power.
namespace Stand {
constexpr uint8_t ids[] = {GonzoDrive::port, GonzoDrive::starboard};
struct Axis { uint32_t stamp, errors; uint8_t state; bool seen; };
static Axis axes[2] = {};
static bool requested, running, failed;
static bool holding, stopping, stopFailed, bootAdopted, stopIssuedForFault;
static uint8_t holdMask;
static uint32_t stopAt, holdWrite, holdStart;
static float holdL, holdR;
static uint32_t requestAt, lastWrite;
static constexpr uint32_t armTimeoutMs = 3000;
static constexpr float stoppedRps = 0.02f, unexpectedRps = 0.05f, unexpectedTurns = 0.05f;
static bool stationary(uint32_t now) {
    return feedbackReady(now) && now-enc1_last_ms <= 200 && now-enc2_last_ms <= 200 &&
           fabsf(encoderVel_L) <= stoppedRps && fabsf(encoderVel_R) <= stoppedRps;
}
// Additive, event-only mission/drivetrain diagnostic, 0x208.
// stage: 1 range, 2 sensors, 3 drive preflight, 4 arming, 5 ready,
// 6 arm/drive failure, 7 zero hold, 8 unexpected movement, 9 stop failure,
// 10 standby hold released, 11 unowned standby state stopped,
// 12 TEST zero pause, 13 fresh range resume, 14 recovery abort,
// 15/16 overspeed recovery, 17/18 one-sample hold/clear, 19 settle wait, 20 settle timeout.
static void report(uint8_t stage, uint8_t detail=0) {
    const uint16_t mm = tof_front_valid && millis()-tof_front_last_ms<=TOF_FRONT_STALE_MS ? tof_front_mm : uint16_t(65535);
    uint8_t b[8] = {1,stage,detail,axes[0].seen?axes[0].state:uint8_t(255),
        axes[1].seen?axes[1].state:uint8_t(255),uint8_t(mm),
        uint8_t(mm>>8),uint8_t(TEST_FRONT_CLEARANCE_MM)};
    muppet_can_send(mcp, 0x208, b, sizeof b);
    Serial.printf("[DRIVE] stage=%u detail=%u states=%u/%u range=%u threshold=%u\n",
        stage,detail,b[3],b[4],tof_front_mm,TEST_FRONT_CLEARANCE_MM);
}
static GonzoDriveGuard::Guard unexpected;
static GonzoBoot::Startup startup;
static GonzoBoot::Diagnostic driveDiag;
static bool bootCalibrationError = false;

static void recordDriveDiag(GonzoBoot::Reason reason, uint32_t now, uint8_t axis=0xff,
                            uint8_t state=0xff, uint32_t errors=0) {
    if (driveDiag.reason != GonzoBoot::Reason::None) return;
    driveDiag.record(reason, startup.phase(now, robotModeIs(RobotMode::BOOT)), axis, state, errors);
    Serial.printf("[DRIVE] first fault: reason=%u phase=%u axis=%u state=%u errors=0x%08lx\n",
                  unsigned(driveDiag.reason), unsigned(driveDiag.phase), unsigned(axis),
                  unsigned(state), (unsigned long)errors);
}
static void observeAxis(unsigned i, uint32_t now) {
    const auto &a=axes[i];
    if (startup.passiveCalibration(robotModeIs(RobotMode::BOOT), a.state)) {
        if (a.errors) {
            bootCalibrationError=true;
            recordDriveDiag(GonzoBoot::Reason::CalibrationError, now, i, a.state, a.errors);
        }
        return;
    }
    // Closed-loop at cold boot is a provisional observation only.
    // No enable is sent; after quiet, verify stationary and establish zero.
    if (robotModeIs(RobotMode::BOOT) && !startup.finished &&
        a.state == AXIS_STATE_CLOSED_LOOP_CONTROL && !a.errors &&
        (!bootAdopted || (holding && (holdMask&(1u<<i))))) return;
    // Owned hold may lose an axis to IDLE without automatically re-enabling it.
    if (holding && a.state == AXIS_STATE_IDLE) holdMask &= ~(1u<<i);
    const bool owned = requested || (holding && (holdMask & (1u<<i)) &&
                         a.state == AXIS_STATE_CLOSED_LOOP_CONTROL);
    const bool confirming = stopping && a.state == AXIS_STATE_CLOSED_LOOP_CONTROL;
    if (!owned && !confirming && a.state != AXIS_STATE_IDLE) {
        recordDriveDiag(GonzoBoot::Reason::UnexpectedState, now, i, a.state, a.errors);
        unexpected.observe(false, false, a.state, AXIS_STATE_IDLE);
    }
}
static bool send(uint8_t axis, uint8_t command, const void *payload, uint8_t len) {
    // Same command layout in 0.5.6 and S1. Pad the state word to DLC 8,
    // matching ODriveArduino. The MUPPET transport remains standard ID.
    const uint16_t id = (axis << 5) | command;
    if (len > 8) return false;
    const bool opened = GONZO_ODRIVE_EXTENDED ? mcp.beginExtendedPacket(id)
                                             : mcp.beginPacket(id);
    if (!opened) return false;
    const auto *bytes = static_cast<const uint8_t *>(payload);
    for (uint8_t i = 0; i < 8; ++i) mcp.write(i < len ? bytes[i] : uint8_t(0));
    return mcp.endPacket();
}
static bool velocities(float left, float right, bool diagnose = false) {
    // Preserve legacy intent signs internally; invert only the Gonzo wire commands.
    const float a[] = {DrivePolarity::intentToRaw(left, true), 0},
                b[] = {DrivePolarity::intentToRaw(right, true), 0};
    const bool portOK = send(ids[0], ODRV_CMD_SET_INPUT_VEL, a, sizeof a);
    const bool starboardOK = send(ids[1], ODRV_CMD_SET_INPUT_VEL, b, sizeof b);
    if (diagnose) {
        if (!portOK) g_systemFaultBits |= GonzoPoll::velocityFault(0);
        if (!starboardOK) g_systemFaultBits |= GonzoPoll::velocityFault(1);
    }
    return portOK && starboardOK;
}
static bool stop() {
    requested = running = holding = false;
    g_selectedMission = MISSION_NONE; // never retain a pre-stop START reservation
    holdMask = 0;
    stopping = true;
    if (robotIsFaulted()) stopIssuedForFault=true;
    stopAt = millis();
    bool ok = velocities(0, 0);
    // Require fresh heartbeats before any subsequent idle polling/enable.
    for (auto &a : axes) a.seen = false;
    const uint32_t idle = AXIS_STATE_IDLE;
    for (auto id : ids) ok &= send(id, ODRV_CMD_SET_AXIS_STATE, &idle, sizeof idle);
    stopFailed = !ok;
    if (!ok) report(9);
    return ok;
}
static void heartbeat(uint16_t id, const uint8_t *data, uint8_t len) {
    for (int i=0; i<2; ++i) {
        if (id != ((ids[i] << 5) | ODRV_CMD_HEARTBEAT)) continue;
        Axis &a = axes[i];
        if (len != 7 && len != 8) { a.seen = false; failed |= requested; return; }
        memcpy(&a.errors, data, 4);
#if GONZO_ODRIVE_LEGACY_056
        // v0.5.6 reports motor, encoder and controller errors in 5..7.
        // Bit 7 of byte 7 means trajectory done. In S1 these bytes differ.
        if (len != 8) { a.seen = false; failed |= requested; return; }
        if (data[5] || data[6] || (data[7] & 0x7f)) a.errors |= 1u;
#endif
        a.state = data[4];
        a.stamp = millis();
        a.seen = true;
        observeAxis(i, a.stamp);
        if (requested && (a.errors || (a.state != AXIS_STATE_CLOSED_LOOP_CONTROL &&
                                      (running || a.state != AXIS_STATE_IDLE))))
            failed = true;
    }
}
// MKS legacy replies to DLC-0 RTRs; it does not broadcast encoder feedback.
static bool pollLegacyEncoders(uint32_t now, bool diagnose = false) {
    if (!startup.elapsed(now)) return true; // no reads in the quiet window
    if (GonzoDrive::pollEncoders) return true;
    static GonzoPoll::Schedule schedule;
    const int slot = schedule.take(now);
    if (slot < 0) return true;
    const uint16_t id = (ids[slot] << 5) | ODRV_CMD_GET_ENCODER_ESTIMATES;
    const bool opened = GONZO_ODRIVE_EXTENDED ? mcp.beginExtendedPacket(id, 0, true)
                                             : mcp.beginPacket(id, 0, true);
    const bool ok = opened && mcp.endPacket();
    // Idle sampling is observational only. Active TX failure still aborts.
    if (!ok && diagnose) g_systemFaultBits |= GonzoPoll::encoderFault(slot);
    return ok;
}
static void pollIdleEncoders(uint32_t now) {
    if (unexpected.latched || requested || running || stopping || holding || (!robotModeIs(RobotMode::STBY) && !robotModeIs(RobotMode::RC_SELECTED))) return;
    for (const auto &a : axes)
        if (!a.seen || a.state != AXIS_STATE_IDLE || now - a.stamp >= GonzoDrive::timeoutMs ||
            (a.errors & ~0x800u)) return;
    // No auto-clear. Idle watchdog fault is allowed for observation ONLY.
    pollLegacyEncoders(now);
}
static void pollVoltage(uint32_t now) {
    static_assert(GonzoDrive::voltageId == ((GonzoDrive::voltageAxis << 5) | ODRV_CMD_BUS_VI));
    static uint32_t lastPoll, consumed;
    static bool polled;
    const Axis &a = axes[GonzoDrive::voltageAxis == ids[0] ? 0 : 1];
    // One remote request per new idle heartbeat. Never clear an idle error.
    if (!startup.elapsed(now) || !GonzoDrive::pollIdleVoltage || unexpected.latched || requested || running || stopping || (!robotModeIs(RobotMode::STBY) && !robotModeIs(RobotMode::RC_SELECTED)) ||
        !a.seen || (a.state != AXIS_STATE_IDLE && !(holding && a.state == AXIS_STATE_CLOSED_LOOP_CONTROL)) || now - a.stamp >= GonzoDrive::timeoutMs ||
        (polled && (consumed == a.stamp || now - lastPoll < GonzoDrive::voltagePollMs))) return;
    polled = true;
    consumed = a.stamp;
    lastPoll = now;
    const bool opened = GONZO_ODRIVE_EXTENDED ? mcp.beginExtendedPacket(GonzoDrive::voltageId, 8, true)
                                             : mcp.beginPacket(GonzoDrive::voltageId, 8, true);
    if (opened) mcp.endPacket();
}
static bool healthy(uint32_t now) {
    for (const auto &a : axes)
        if (!a.seen || a.errors || now - a.stamp >= GonzoDrive::timeoutMs) return false;
    return true;
}
static bool both(uint8_t state) {
    return axes[0].state == state && axes[1].state == state;
}
static bool permissibleStates() {
    for (const auto &a:axes)
        if (a.state != AXIS_STATE_IDLE && a.state != AXIS_STATE_CLOSED_LOOP_CONTROL) return false;
    return true;
}
static bool establishHold(uint32_t now, bool configure) {
    if (!healthy(now) || !permissibleStates() || !stationary(now)) return false;
    // Configure only when taking ownership of an observed boot closed-loop.
    // Zero is sent before and after mode configuration. Never enable IDLE here.
    if (configure && !velocities(0,0,true)) return false;
    const uint32_t mode[] = {2, 1};
    if (configure) for (unsigned i=0;i<2;++i)
        if (axes[i].state == AXIS_STATE_CLOSED_LOOP_CONTROL &&
            !send(ids[i], ODRV_CMD_SET_CONTROLLER_MODE, mode, sizeof mode)) return false;
    if (!velocities(0,0,true)) return false;
    holdMask = 0;
    for (unsigned i=0;i<2;++i)
        if (axes[i].state == AXIS_STATE_CLOSED_LOOP_CONTROL) holdMask |= 1u<<i;
    holding = holdMask != 0;
    requested = running = false;
    holdWrite = holdStart = now;
    holdL=encoderPos_L; holdR=encoderPos_R;
    return true;
}
static bool begin(uint32_t now) {
    // START is processed in the RX pump before service(); a new request
    // must not erase evidence of unexpected motion in the previous hold.
    if (holding && feedbackReady(now) &&
        (fabsf(encoderVel_L)>unexpectedRps || fabsf(encoderVel_R)>unexpectedRps ||
         fabsf(encoderPos_L-holdL)>unexpectedTurns || fabsf(encoderPos_R-holdR)>unexpectedTurns)) {
        report(8); g_systemFaultBits |= FAULT_BIT_DRIVE_SAFETY;
        recordDriveDiag(GonzoBoot::Reason::ReadinessLost,now);
        stop(); robotSetMode(RobotMode::FAULT); return false;
    }
    if (!startup.finished || !startup.elapsed(now) || unexpected.latched || stopping ||
        !healthy(now) || !permissibleStates() || !stationary(now)) {
        report(3, (!healthy(now)?1:0)|(!stationary(now)?2:0)|
                  (!permissibleStates()?4:0)|(stopping?8:0)|
                  (!startup.finished||unexpected.latched?16:0)); return false;
    }
    for (unsigned i=0;i<2;++i) {
        if (axes[i].state == AXIS_STATE_CLOSED_LOOP_CONTROL && !(holding && (holdMask&(1u<<i)))) {
            report(3, uint8_t(32u<<i)); return false;
        }
    }
    const uint32_t mode[] = {2, 1}, closed = AXIS_STATE_CLOSED_LOOP_CONTROL;
    // Zero before any mode changes, configure IDLE axes only; existing hold is owned.
    bool ok = velocities(0,0,true);
    for (unsigned i=0;i<2 && ok;++i)
        if (axes[i].state == AXIS_STATE_IDLE)
            ok = send(ids[i], ODRV_CMD_SET_CONTROLLER_MODE, mode, sizeof mode);
    if (ok) ok = velocities(0,0,true);
    for (unsigned i=0;i<2 && ok;++i)
        if (axes[i].state == AXIS_STATE_IDLE)
            ok = send(ids[i], ODRV_CMD_SET_AXIS_STATE, &closed, sizeof closed);
    if (!ok) { report(6,1); stop(); robotSetMode(RobotMode::FAULT); return false; }
    holdL=encoderPos_L; holdR=encoderPos_R;
    requestAt = lastWrite = millis();
    failed = running = holding = false;
    holdMask = 0;
    requested = true;
    report(4);
    return true;
}
static void service(uint32_t now) {
    if (!robotIsFaulted()) stopIssuedForFault=false;
    // Ingested heartbeats can set the latch even if a later heartbeat
    // in the same CAN RX pump reports IDLE. Check cached observations too.
    if (!requested)
        for (unsigned i=0;i<2;++i)
            if (axes[i].seen && now-axes[i].stamp < GonzoDrive::timeoutMs)
                observeAxis(i, now); // phase, not timestamp ageing, classifies calibration
    if (stopping && robotIsFaulted()) stopIssuedForFault=true;
    if (stopping && !stopFailed && healthy(now) && both(AXIS_STATE_IDLE)) {
        stopping=false;
        if (unexpected.pending) unexpected.didAttempt(now);
        if (!robotIsFaulted() && (robotModeIs(RobotMode::STBY) || robotModeIs(RobotMode::RC_SELECTED))) {
            unexpected.clear(true);
            driveDiag = {};
            enc1_valid=enc2_valid=false; // require new samples before a separate START
        }
    }
    if (stopping && now-stopAt >= GonzoDrive::timeoutMs) {
        report(9);
        if (!robotModeIs(RobotMode::ESTOP)) robotSetMode(RobotMode::FAULT);
        else faultBeforeStop=true;
        g_systemFaultBits |= FAULT_BIT_DRIVE_SAFETY;
        stop(); // bounded retry of stop only
    }
    if (stopping && stopFailed) {
        if (!robotModeIs(RobotMode::ESTOP)) robotSetMode(RobotMode::FAULT);
        else faultBeforeStop=true;
        g_systemFaultBits |= FAULT_BIT_DRIVE_SAFETY;
    }
    if (unexpected.latched) {
        const bool disarmed = !requested && !g_mission.active &&
            (robotModeIs(RobotMode::STBY) || robotModeIs(RobotMode::RC_SELECTED));
        g_selectedMission = MISSION_NONE;
        if (!disarmed && !robotIsFaulted()) {
            // BOOT or active authority discrepancy remains a genuine fault.
            g_systemFaultBits |= robotModeIs(RobotMode::BOOT) ?
                FAULT_BIT_DRIVE_STARTUP : FAULT_BIT_DRIVE_SAFETY;
            robotSetMode(RobotMode::FAULT);
            if (g_mission.active) missionAbort(ABORT_CAN_FAULT);
            else sendMissionFault(ABORT_CAN_FAULT);
        }
        // Experimental standby policy: stop, confirm IDLE, then permit a new
        // deliberate selection. No unauthorized-activation fault latch.
        if (unexpected.due(now) && !stopping) {
            unexpected.didAttempt(now);
            if (disarmed) report(11);
            if (!stop()) {
                g_systemFaultBits |= FAULT_BIT_DRIVE_SAFETY;
                if (robotModeIs(RobotMode::ESTOP)) faultBeforeStop=true;
                else robotSetMode(RobotMode::FAULT);
            }
        }
        return;
    }
    if (stopping) return;
    if (holding && robotModeIs(RobotMode::BOOT)) return;
    if (holding) {
        const bool safeMode=robotModeIs(RobotMode::STBY)||robotModeIs(RobotMode::RC_SELECTED);
        const bool motion=feedbackReady(now) &&
            (fabsf(encoderVel_L)>unexpectedRps || fabsf(encoderVel_R)>unexpectedRps ||
             fabsf(encoderPos_L-holdL)>unexpectedTurns || fabsf(encoderPos_R-holdR)>unexpectedTurns);
        // Each bit identifies the actual internal gate at the fault instant.
        // External CAN seeing a reply does not prove our RX accepted it.
        const bool portOK=enc1_valid && now-enc1_last_ms<=200 &&
            isfinite(encoderPos_L) && isfinite(encoderVel_L);
        const bool starOK=enc2_valid && now-enc2_last_ms<=200 &&
            isfinite(encoderPos_R) && isfinite(encoderVel_R);
        const uint8_t blocked=(!safeMode?1:0)|(!healthy(now)?2:0)|
            (!permissibleStates()?4:0)|(bumperTriggered?8:0)|
            (!tiltReady(now)?16:0)|(!(rangeReady(now)||testRange.clear(now))?32:0)|
            (!portOK?64:0)|(!starOK?128:0);
        if (blocked || motion || !feedbackReady(now)) {
            // Preserve 1.0.12's conservative stop gates, but a lost standby
            // hold is not a latched unauthorized-activation fault.
            const uint8_t reason = blocked ? blocked : uint8_t(0xC0);
            if (motion) report(8);
            else report(10,reason);
            const bool ok=stop();
            if (motion || !ok || !safeMode) {
                g_systemFaultBits |= FAULT_BIT_DRIVE_SAFETY;
                recordDriveDiag(GonzoBoot::Reason::ReadinessLost,now);
                if (!robotModeIs(RobotMode::ESTOP)) robotSetMode(RobotMode::FAULT);
                else faultBeforeStop=true;
            } else {
                // Clear the reservation; stop confirmation and fresh samples
                // required before a new explicit mission selection/start.
                robotSetMode(RobotMode::STBY);
            }
            return;
        }
        if (!holdMask) { holding=false; return; }
        if (now-holdWrite>=50) {
            if (!velocities(0,0,true)) { report(6,3); stop(); robotSetMode(RobotMode::FAULT); return; }
            holdWrite=now;
        }
        if (!pollLegacyEncoders(now,true)) { report(6,4); stop(); robotSetMode(RobotMode::FAULT); }
        return;
    }
    if (!requested) return;
    if (!running && feedbackReady(now) &&
        (fabsf(encoderVel_L)>unexpectedRps || fabsf(encoderVel_R)>unexpectedRps ||
         fabsf(encoderPos_L-holdL)>unexpectedTurns || fabsf(encoderPos_R-holdR)>unexpectedTurns)) {
        report(8); stop(); robotSetMode(RobotMode::FAULT);
        if (g_mission.active) missionAbort(ABORT_CAN_FAULT);
        return;
    }
    if (failed || !healthy(now) || (!running && now - requestAt >= armTimeoutMs) ||
        (running && (!both(AXIS_STATE_CLOSED_LOOP_CONTROL) || now - lastWrite > 250))) {
        report(6,5);
        stop();
        robotSetMode(RobotMode::FAULT);
        if (g_mission.active) missionAbort(ABORT_CAN_FAULT);
        return;
    }
    if (!running && both(AXIS_STATE_CLOSED_LOOP_CONTROL) &&
        int32_t(axes[0].stamp-requestAt)>0 && int32_t(axes[1].stamp-requestAt)>0 &&
        int32_t(enc1_last_ms-requestAt)>0 && int32_t(enc2_last_ms-requestAt)>0 &&
        stationary(now) &&
        (!(g_mission.active && currentMission==MISSION_TEST) || testRange.armClear(now))) {
        running = true;
        lastWrite = now - 20;
        report(5);
        if (g_mission.active) { g_mission.startMs=now; g_mission.stepStartMs=now; sendMissionStart(currentMission); }
    }
}
// BOOT startup checks run after the existing unauthorized-state guard.
// No regular drive output is authorized until both drives prove clean IDLE
// or provisionally observed closed-loop, and new stationary feedback.
// No axis is enabled here; deliberate reset/reboot is required on failure.
static void startupFault(GonzoBoot::Reason why, uint32_t now, uint8_t axis=0xff,
                         uint8_t state=0xff, uint32_t errors=0) {
    recordDriveDiag(why, now, axis, state, errors);
    startup.finish();
    g_systemFaultBits |= FAULT_BIT_DRIVE_STARTUP;
    g_selectedMission = MISSION_NONE;
    stop(); // safety override, even inside the quiet interval
    if (robotModeIs(RobotMode::ESTOP)) faultBeforeStop = true;
    else robotSetMode(RobotMode::FAULT);
    sendMissionFault(ABORT_CAN_FAULT);
}
static void serviceStartup(uint32_t now) {
    startup.tick(now);
    if (startup.finished) return;
    if (!robotModeIs(RobotMode::BOOT)) {
        startup.finish(); // fault/ESTOP never converted back to BOOT
        return;
    }
    if (bootCalibrationError) { startupFault(GonzoBoot::Reason::CalibrationError, now); return; }
    if (bumperTriggered) { startupFault(GonzoBoot::Reason::Bumper, now); return; }
    if (imu_fresh && now-imu_last_ms <= IMU_TIMEOUT_MS &&
        (fabsf(imu_roll_deg) >= TILT_FAULT_DEG || fabsf(imu_pitch_deg) >= TILT_FAULT_DEG)) {
        tiltFaultLatch = true;
        g_systemFaultBits |= FAULT_BIT_TILT;
        startupFault(GonzoBoot::Reason::Tilt, now);
        return;
    }
    if (!startup.elapsed(now)) return;
    if (!startup.verifying) {
        // Require BOTH observations received after the minimum quiet interval.
        // An old calibration/IDLE sample is neither a failure nor readiness.
        // No motor requests while awaiting these observations.
        bool ready=true;
        for (unsigned i=0;i<2;++i) {
            const auto &a=axes[i];
            const bool fresh=a.seen && now-a.stamp < GonzoDrive::timeoutMs;
            const bool post=fresh && startup.postQuiet(a.stamp);
            if (post && a.errors) {
                startupFault(GonzoBoot::Reason::DriveError, now, i, a.state, a.errors);
                return;
            }
            if (!post || (a.state != AXIS_STATE_IDLE && a.state != AXIS_STATE_CLOSED_LOOP_CONTROL)) ready=false;
        }
        // At the hard deadline, fail even if a heartbeat arrives on that tick.
        if (startup.readinessExpired(now)) {
            for (unsigned i=0;i<2;++i) {
                const auto &a=axes[i];
                if (!a.seen || now-a.stamp >= GonzoDrive::timeoutMs || !startup.postQuiet(a.stamp)) {
                    startupFault(GonzoBoot::Reason::MissingHeartbeat, now, i,
                                 a.seen ? a.state : 0xff, a.seen ? a.errors : 0);
                    return;
                }
                if (a.state != AXIS_STATE_IDLE) {
                    startupFault(GonzoBoot::Reason::CalibrationTimeout, now, i, a.state, a.errors);
                    return;
                }
            }
            startupFault(GonzoBoot::Reason::CalibrationTimeout, now);
            return;
        }
        if (!ready) return;
        startup.startVerify(now);
        enc1_valid = enc2_valid = false;
        Serial.println(F("[BOOT] fresh clean drive pair; checking stationary encoders"));
    }
    for (unsigned i=0;i<2;++i) {
        const auto &a=axes[i];
        if (!a.seen || now-a.stamp >= GonzoDrive::timeoutMs || a.errors ||
            (a.state != AXIS_STATE_IDLE && a.state != AXIS_STATE_CLOSED_LOOP_CONTROL)) {
            startupFault(GonzoBoot::Reason::ReadinessLost, now, i,
                         a.seen ? a.state : 0xff, a.seen ? a.errors : 0);
            return;
        }
    }
    const bool portOK=enc1_valid && now-enc1_last_ms <= 200 &&
                       isfinite(encoderPos_L) && isfinite(encoderVel_L) && fabsf(encoderVel_L) <= 0.02f;
    const bool starboardOK=enc2_valid && now-enc2_last_ms <= 200 &&
                       isfinite(encoderPos_R) && isfinite(encoderVel_R) && fabsf(encoderVel_R) <= 0.02f;
    if (feedbackReady(now) && (fabsf(encoderVel_L)>unexpectedRps || fabsf(encoderVel_R)>unexpectedRps)) {
        report(8);
        startupFault(GonzoBoot::Reason::ReadinessLost,now); return;
    }
    if (startup.expired(now)) {
        const uint8_t axis=!portOK ? 0 : !starboardOK ? 1 : 0xff;
        startupFault(GonzoBoot::Reason::EncoderTimeout, now, axis,
                     axis<2 ? axes[axis].state : 0xff, axis<2 ? axes[axis].errors : 0);
        return;
    }
    if (feedbackReady(now) && portOK && starboardOK) {
        if (bootAdopted && (fabsf(encoderPos_L-holdL)>unexpectedTurns ||
                           fabsf(encoderPos_R-holdR)>unexpectedTurns)) {
            startupFault(GonzoBoot::Reason::ReadinessLost,now); return;
        }
        if (!both(AXIS_STATE_IDLE) && !bootAdopted) {
            if (!tiltReady(now) || bumperTriggered || !(rangeReady(now)||testRange.clear(now))) {
                startupFault(GonzoBoot::Reason::ReadinessLost,now); return;
            }
            if (!establishHold(now,true)) { startupFault(GonzoBoot::Reason::ReadinessLost,now); return; }
            bootAdopted=true;
            enc1_valid=enc2_valid=false;
            startup.startVerify(now);
            return;
        }
        if (bootAdopted && (int32_t(axes[0].stamp-holdStart)<=0 ||
                            int32_t(axes[1].stamp-holdStart)<=0)) {
            pollLegacyEncoders(now); return;
        }
        startup.finish();
        g_selectedMission = MISSION_NONE;
        robotSetMode(RobotMode::STBY);
        Serial.println(F("[BOOT] both drives ready for STBY (no motion authority)"));
        return;
    }
    pollLegacyEncoders(now);
}
} // namespace Stand
#endif

static bool testEncoderReady(uint32_t now) {
#if MCEN_WAVESHARE_CAN
    if (g_mission.active && currentMission==MISSION_TEST)
        return feedbackReady(now) && now-enc1_last_ms<=200 && now-enc2_last_ms<=200;
#endif
    return feedbackReady(now);
}
static bool motionReadyExceptRange(uint32_t now)
{
#if MCEN_WAVESHARE_CAN
    if (Stand::unexpected.latched || !Stand::healthy(now) ||
        (Stand::requested && Stand::failed)) return false;
#endif
    return !robotIsFaulted() && !tiltFaultLatch && !bumperTriggered &&
           tiltReady(now) && testEncoderReady(now);
}
#if MCEN_WAVESHARE_CAN
static bool testHoldAllowed(uint32_t now) {
    return g_mission.active && currentMission==MISSION_TEST && g_stepRT.started &&
        robotModeIs(RobotMode::AUTO) && Stand::requested && Stand::running &&
        Stand::both(AXIS_STATE_CLOSED_LOOP_CONTROL) && !Stand::stopping &&
        !g_odrive_stalled && g_activeAuthority==MotionAuthority::MISSION &&
        !testRangePause.active && testRange.holdAllowed(now) &&
        now-standTurn.started<GonzoStandTurn::timeoutMs &&
        !standTurn.speedRecoveryExpired(now);
}
#endif
static bool motionReady(uint32_t now) {
#if MCEN_WAVESHARE_CAN
    if (g_mission.active && currentMission==MISSION_TEST)
        return motionReadyExceptRange(now) && (testRange.clear(now)||testHoldAllowed(now)) && !testRangePause.active;
#endif
    return motionReadyExceptRange(now) && rangeReady(now);
}
// Freeze the first failed gate before cleanup; publish only after output/stop.
#if MCEN_WAVESHARE_CAN
static uint8_t diagGate[8], diagAges[8], diagDrive[8];
static bool diagPending=false;
static uint8_t age10(uint32_t now,uint32_t stamp,bool valid) {
    const uint32_t n=(now-stamp)/10;
    return valid && n<255 ? uint8_t(n) : 255;
}
#endif
static void captureGate(uint8_t site,MissionAbortReason reason,uint32_t now,
                        uint8_t checked,uint8_t result) {
#if MCEN_WAVESHARE_CAN
    if (diagPending) return;
    const uint32_t encLimit=(g_mission.active && currentMission==MISSION_TEST)?201:ENC_WD_TIMEOUT_MS;
    const uint8_t gates=(!testRange.clear(now)?1:0) | (!tiltReady(now)?2:0) |
        ((!enc1_valid || now-enc1_last_ms>=encLimit || !isfinite(encoderPos_L) || !isfinite(encoderVel_L))?4:0) |
        ((!enc2_valid || now-enc2_last_ms>=encLimit || !isfinite(encoderPos_R) || !isfinite(encoderVel_R))?8:0) |
        ((!Stand::healthy(now) || Stand::failed || Stand::unexpected.latched)?16:0) |
        (bumperTriggered?32:0) | ((robotIsFaulted()||tiltFaultLatch)?64:0) | (testRange.statusPending?128:0);
    const uint8_t a[]={1,site,uint8_t(reason),gates,uint8_t(g_activeAuthority),uint8_t(checked),testRange.quality,testRange.raw};
    const uint8_t b[]={1,site,age10(now,testRange.sampleAt,testRange.haveSample),
        age10(now,testRange.pendingSince,testRange.statusPending),age10(now,imu_last_ms,imu_fresh),
        age10(now,enc1_last_ms,enc1_valid),age10(now,enc2_last_ms,enc2_valid),testRange.failures};
    const auto &l=Stand::axes[0]; const auto &r=Stand::axes[1];
    const uint8_t flags=(l.errors?1:0)|(r.errors?2:0)|(testRange.atomic?4:0)|(testRange.statusPending?8:0);
    const uint8_t c[]={1,site,age10(now,l.stamp,l.seen),age10(now,r.stamp,r.seen),
        uint8_t(l.seen?l.state:255),uint8_t(r.seen?r.state:255),flags,result};
    memcpy(diagGate,a,8); memcpy(diagAges,b,8); memcpy(diagDrive,c,8);
    diagPending=true;
#else
    (void)site; (void)reason; (void)now; (void)checked; (void)result;
#endif
}
static void flushGate() {
#if MCEN_WAVESHARE_CAN
    if (!diagPending) return;
    diagPending=false;
    muppet_can_send(mcp,CAN_MISSION_DIAGNOSTIC,diagGate,8);
    muppet_can_send(mcp,CAN_MISSION_DIAGNOSTIC_AGES,diagAges,8);
    muppet_can_send(mcp,CAN_MISSION_DIAGNOSTIC_DRIVES,diagDrive,8);
    Serial.printf("[GATE] site=%u reason=%u bits=%02x auth=%u/%u range=%u/%u ages10=%u/%u/%u/%u/%u failures=%u drive=%u/%u result=%u\n",
        diagGate[1],diagGate[2],diagGate[3],diagGate[4],diagGate[5],diagGate[6],diagGate[7],
        diagAges[2],diagAges[3],diagAges[4],diagAges[5],diagAges[6],diagAges[7],diagDrive[4],diagDrive[5],diagDrive[7]);
#endif
}
static MissionAbortReason readinessReason(uint32_t now) {
    if (bumperTriggered) return ABORT_COLLISION;
#if MCEN_WAVESHARE_CAN
    if (testRange.near) return ABORT_COLLISION;
    if (!Stand::healthy(now) || Stand::failed || Stand::unexpected.latched) return ABORT_CAN_FAULT;
#else
    if (tof_front_valid && tof_front_mm<=TOF_HARD_STOP_MM) return ABORT_COLLISION;
#endif
    if (tiltFaultLatch) return ABORT_IMU_FAULT;
    if (!testEncoderReady(now)) return ABORT_ENCODER_FEEDBACK_LOSS;
    if (!tiltReady(now)) return ABORT_SENSOR_LOSS;
    if (robotIsFaulted()) return ABORT_AUTHORITY_ERROR;
#if MCEN_WAVESHARE_CAN
    if (g_mission.active && currentMission==MISSION_TEST)
        return !testRange.clear(now)?ABORT_SENSOR_LOSS:ABORT_AUTHORITY_ERROR;
#endif
    if (!rangeReady(now)) return ABORT_SENSOR_LOSS;
    return ABORT_AUTHORITY_ERROR;
}
#if MCEN_WAVESHARE_CAN
static bool testArming() {
    return g_mission.active && currentMission==MISSION_TEST && Stand::requested && !Stand::running;
}
static bool testArmingSafe(uint32_t now) {
    return testArming() && robotModeIs(RobotMode::AUTO) && !Stand::stopping &&
        !Stand::failed && motionReadyExceptRange(now) && Stand::stationary(now) &&
        now-Stand::requestAt<Stand::armTimeoutMs &&
        (testRange.armClear(now) || testRange.armWait(now));
}
static void abortTestArming(uint32_t now) {
    // Preserve the existing stage-2 gate mask for dashboard and blackbox.
    const uint8_t blocked = (!Stand::healthy(now)?1:0) |
        (!Stand::stationary(now)?2:0) | (!tiltReady(now)?4:0) |
        (!(testRange.armClear(now)||testRange.armWait(now))?8:0) |
        (bumperTriggered?16:0);
    Stand::report(2,blocked);
    const auto reason=readinessReason(now);
    captureGate(1,reason,now,uint8_t(MotionAuthority::NONE),255);
    missionAbort(reason);
}
static bool testPauseSafe(uint32_t now) {
    return testRangePause.active && !testRangePause.expired(now) &&
        g_mission.active && currentMission==MISSION_TEST && robotModeIs(RobotMode::AUTO) &&
        Stand::requested && Stand::running && Stand::both(AXIS_STATE_CLOSED_LOOP_CONTROL) &&
        !Stand::stopping && motionReadyExceptRange(now) &&
        now-enc1_last_ms<=200 && now-enc2_last_ms<=200 &&
        !testRangePause.lostAgain(now,testRange) && !testRange.near && !g_odrive_stalled &&
        now-standTurn.started<GonzoStandTurn::timeoutMs;
}
static bool beginTestRangePause(uint32_t now) {
    if (testRangePause.active) return true;
    if (!(g_mission.active && currentMission==MISSION_TEST && Stand::requested && Stand::running &&
          g_stepRT.started && !testRange.clear(now) && !testHoldAllowed(now) && testRange.mayPause(now) &&
          motionReadyExceptRange(now) && robotModeIs(RobotMode::AUTO))) return false;
    testRangePause.start(now,testRange);
    missionSetIntent(0,0);
    rangePauseReportPending=true; rangeHoldReported=false;
    return true;
}
static void applyTestPauseZero() {
    driveSetVelocity(0,0);
    if (rangePauseReportPending && g_mission.active && testRangePause.active) {
        rangePauseReportPending=false;
        Stand::report(12,testRange.failures);
    }
}
static void abortTestPause(uint8_t site,uint32_t now) {
    const bool settleTimeout=testRangePause.settling && testRangePause.expired(now) &&
        testRange.clear(now) && !testRangePause.lostAgain(now,testRange);
    const auto reason=testRange.near?ABORT_COLLISION:
        !testEncoderReady(now)?ABORT_ENCODER_FEEDBACK_LOSS:
        !motionReadyExceptRange(now)?readinessReason(now):
        !robotModeIs(RobotMode::AUTO)?ABORT_AUTHORITY_ERROR:
        !Stand::requested || !Stand::running || !Stand::both(AXIS_STATE_CLOSED_LOOP_CONTROL) ||
            Stand::stopping?ABORT_CAN_FAULT:
        now-standTurn.started>=GonzoStandTurn::timeoutMs?ABORT_TIMEOUT:
        g_odrive_stalled?ABORT_STALL: settleTimeout?ABORT_TIMEOUT:ABORT_SENSOR_LOSS;
    captureGate(site,reason,now,uint8_t(MotionAuthority::NONE),255);
    // Do not mislabel an independent motion/authority/drive fault as range loss.
    if (reason==ABORT_SENSOR_LOSS) Stand::report(14,testRange.failures);
    else if (reason==ABORT_TIMEOUT && settleTimeout) Stand::report(20,testRange.failures);
    missionAbort(reason);
}
#endif

static MotionAuthority resolveMotionAuthority(uint32_t now)
{
    if (robotIsFaulted() || tiltFaultLatch) return MotionAuthority::ESTOP;
    if (!motionReady(now)) return MotionAuthority::NONE;
    if (robotModeIs(RobotMode::RC) && rcFresh(now)) return MotionAuthority::RC;
    if (!robotModeIs(RobotMode::AUTO) || !g_mission.active)
        return MotionAuthority::NONE;
    if (mission_allows_sentinel && sentinelFresh(now)) return MotionAuthority::SENTINEL;
    return MotionAuthority::MISSION;
}

// Recheck the selected source at the final write boundary.
static void applyMotionAuthority(uint32_t now_ms)
{
#if MCEN_WAVESHARE_CAN
    // Arm-only: never send nonzero while waiting for range confirmation.
    // Separate from the running-mission pause; all other gates still apply.
    if (testArming()) {
        const uint32_t now=millis();
        if (testArmingSafe(now)) driveSetVelocity(0,0);
        else abortTestArming(now);
        return;
    }
    const uint32_t rangeNow=millis();
    // Also intercept range-only loss between missionTick and authority selection.
    if (beginTestRangePause(rangeNow)) {
        if (testPauseSafe(rangeNow)) applyTestPauseZero();
        else abortTestPause(2,rangeNow);
        return;
    }
    if (g_mission.active && currentMission==MISSION_TEST && !motionReady(rangeNow)) {
        const auto reason=readinessReason(rangeNow);
        captureGate(8,reason,rangeNow,uint8_t(MotionAuthority::NONE),255);
        missionAbort(reason);
        return;
    }
#endif
    float vL = 0.0f;
    float vR = 0.0f;
    uint32_t finalNow=0;
    MotionAuthority checked=MotionAuthority::NONE;
    const char *src = "NONE";
#if MCEN_WAVESHARE_CAN
    bool rangeHold=false;
#endif

    // ----------------------------------------------------------
    // Select intent based on resolved authority
    // ----------------------------------------------------------
    switch (g_activeAuthority)
    {
        case MotionAuthority::RC:
            vL  = g_intent_rc.vL;
            vR  = g_intent_rc.vR;
            src = "RC";
            break;

        case MotionAuthority::MISSION:
            vL  = g_intent_mission.vL;
            vR  = g_intent_mission.vR;
            src = "MISSION";
            break;

        case MotionAuthority::SENTINEL:
            vL  = g_intent_sentinel.vL;
            vR  = g_intent_sentinel.vR;
            src = "SENTINEL";
            break;

        case MotionAuthority::ESTOP:
        case MotionAuthority::NONE:
        default:
            // Hard stop: no backend ambiguity
#if MCEN_WAVESHARE_CAN
            if (!(Stand::holding && !robotIsFaulted() && !bumperTriggered && tiltReady(now_ms) && (rangeReady(now_ms)||testRange.clear(now_ms))))
#endif
                driveStop();
            odriveLastCommandMs = now_ms;
            goto log_and_exit;
    }

    // ----------------------------------------------------------
    // Apply to drive backend
    // ----------------------------------------------------------
    finalNow=millis();
    checked=resolveMotionAuthority(finalNow);
    if (!isfinite(vL) || !isfinite(vR) || checked != g_activeAuthority) {
#if MCEN_WAVESHARE_CAN
        if (isfinite(vL) && isfinite(vR) && beginTestRangePause(finalNow)) {
            if (testPauseSafe(finalNow)) applyTestPauseZero();
            else abortTestPause(2,finalNow);
            return;
        }
#endif
        const auto reason=(!isfinite(vL)||!isfinite(vR))?ABORT_VELOCITY_ERROR:
            !testEncoderReady(finalNow)?ABORT_ENCODER_FEEDBACK_LOSS:ABORT_AUTHORITY_ERROR;
        captureGate(3,reason,finalNow,uint8_t(checked),255);
        driveStop();
        robotSetMode(RobotMode::FAULT);
        if (g_mission.active) missionAbort(reason);
        else sendMissionFault(reason);
        return;
    }
#if MCEN_WAVESHARE_CAN
    rangeHold=testHoldAllowed(finalNow);
    if (rangeHold) {
        vL=GonzoTestRange::heldCommand(g_cmd_vL,vL);
        vR=GonzoTestRange::heldCommand(g_cmd_vR,vR);
    }
#endif
    driveSetVelocity(constrain(vL, -ROBOT.max_speed_rev, ROBOT.max_speed_rev),
                     constrain(vR, -ROBOT.max_speed_rev, ROBOT.max_speed_rev));
#if MCEN_WAVESHARE_CAN
    if (g_mission.active && currentMission==MISSION_TEST && rangeHold!=rangeHoldReported) {
        rangeHoldReported=rangeHold;
        Stand::report(rangeHold?17:18, testRange.failures);
    }
#endif
    odriveLastCommandMs = now_ms;

log_and_exit:

    // ----------------------------------------------------------
    // Edge-based authoritative logging
    // ----------------------------------------------------------
    if (DBG_MOTION)
    {
        static MotionAuthority lastAuth = MotionAuthority::NONE;
        static float lastVL = 0.0f;
        static float lastVR = 0.0f;

        bool authChanged = (g_activeAuthority != lastAuth);
        bool cmdChanged  =
            fabsf(g_cmd_vL - lastVL) > 0.001f ||
            fabsf(g_cmd_vR - lastVR) > 0.001f;

        if (authChanged || cmdChanged)
        {
            Serial.print(F("[CMD] src="));
            Serial.print(src);

            Serial.print(F(" vL="));
            Serial.print(g_cmd_vL, 3);
            Serial.print(F(" vR="));
            Serial.print(g_cmd_vR, 3);

#if ROBOT_USE_STEPPER
            Serial.print(F(" stepper_vel="));
            Serial.print(g_cmd_stepper_vel);
            Serial.print(F(" stepper_turn="));
            Serial.print(g_cmd_stepper_turn);
            Serial.print(F(" backend=STEPPER"));
#else
            Serial.print(F(" backend=ODRIVE"));
#endif

            Serial.print(F(" rcFresh="));
            Serial.print(rcFresh(now_ms));

            Serial.print(F(" armed="));
            Serial.print(g_rcArmState == RcArmState::ARMED);

            Serial.println();

            lastAuth = g_activeAuthority;
            lastVL   = g_cmd_vL;
            lastVR   = g_cmd_vR;
        }
    }
}



// =====================================================
// MissionStart – initializes mission state (v0.2)
// =====================================================

static bool supportedPlan(MissionID id)
{
    size_t n = 0;
    if (MCEN_WAVESHARE_CAN && id != MISSION_TEST) return false;
    const MissionStep *steps = resolveMissionTable(id, n);
    if (!steps || !n || n > 255 || steps[n-1].action != MissionAction::ACT_END) return false;
    for (size_t i = 0; i < n; ++i) {
        const MissionStep &s = steps[i];
        if (!isfinite(s.param) || !isfinite(s.param2)) return false;
        switch (s.action) {
            case MissionAction::ACT_DRIVE_FWD_TIME: if (!s.durationMs) return false; break;
            case MissionAction::ACT_DRIVE_DIST:
            case MissionAction::ACT_TURN_TO_HEADING:
            case MissionAction::ACT_WALL_FOLLOW:
            case MissionAction::ACT_WAIT_MS:
            case MissionAction::ACT_STOP:
            case MissionAction::ACT_BUZZER: break;
            case MissionAction::ACT_TURN_RELATIVE: if (fabsf(s.param) > 180) return false; break;
            case MissionAction::ACT_ONESHOT:
                if (s.param < 0 || s.param > (float)OneShotOp::OS_BUZZER_ERROR ||
                    s.param != floorf(s.param)) return false;
                break;
            case MissionAction::ACT_END: return i + 1 == n;
            default: return false;
        }
    }
    return false;
}

static void startMission(MissionID m) {
  if (!supportedPlan(m) || !robotModeIs(RobotMode::STBY)) return;
#if MCEN_WAVESHARE_CAN
  const uint32_t now = millis();
  if (!testRange.clear(now)) {
    const bool near = testRange.near;
    Stand::report(1,near?1:2);
    Serial.printf("[TEST] rejected: front range mm=%u age=%lu valid=%d (need >150 mm or qualified no-return)\n",
                  tof_front_mm, (unsigned long)(now-tof_front_last_ms), rangeReady(now));
    const auto reason=near?ABORT_COLLISION:ABORT_SENSOR_LOSS;
    captureGate(4,reason,now,uint8_t(MotionAuthority::NONE),255);
    sendMissionFault(reason);
    return;
  }
#endif
#if MCEN_WAVESHARE_CAN
  if (!motionReadyExceptRange(millis()) || !testRange.clear(millis())) {
#else
  if (!motionReady(millis())) {
#endif
#if MCEN_WAVESHARE_CAN
    const uint32_t now = millis();
    Stand::report(2, (!Stand::healthy(now)?1:0)|(!feedbackReady(now)?2:0)|(!tiltReady(now)?4:0)|(!rangeReady(now)?8:0)|(bumperTriggered?16:0));
    Serial.printf("[TEST] rejected: heartbeatOK=%d encoderOK=%d tiltOK=%d rangeOK=%d bumper=%d\n",
                  Stand::healthy(now), feedbackReady(now), tiltReady(now), rangeReady(now), bumperTriggered);
    const auto reason=readinessReason(now);
    captureGate(5,reason,now,uint8_t(MotionAuthority::NONE),255);
    sendMissionFault(reason);
#endif
    return;
  }
#if MCEN_WAVESHARE_CAN
  if (!Stand::begin(millis())) {
      Serial.println(F("[TEST] both axes must be fault-free, fresh and stationary in IDLE or owned zero hold."));
      sendMissionFault(ABORT_CAN_FAULT);
      return;
  }
#endif
#if MCEN_WAVESHARE_CAN
  testRangePause.reset(); rangePauseReportPending=false; rangeHoldReported=false; speedRecoveryStagePending=0;
#endif
  g_stepRT = {};
  g_mission.startMs = millis();
  missionSetIntent(0, 0);
  // Gate Magellan on nav-GPS capability
  if (!ROBOT_HAS_NAV_GPS && m == MISSION_MAGELLAN) {
    if (DBG_MISC) {
      Serial.println(F("[MISSION] Magellan not supported on this robot (has_nav_gps=false)"));
    }
    // Beep error, do not start mission
    oneshot_buzzerError();
    return;
  }

  currentMission = m;

  if (m == MISSION_NONE) {
    missionAbort(ABORT_TIMEOUT);
    return;
  }

  size_t count = 0;
  const MissionStep *tbl = resolveMissionTable(m, count);
  if (!tbl || count == 0) {
    if (DBG_MISC) {
      Serial.println(F("[MISSION] No table for mission, abort"));
    }
    missionAbort(ABORT_TIMEOUT);
    return;
  }

  currentMissionName      = missionNames[m];
  g_mission.steps         = tbl;
  g_mission.index         = 0;
  g_mission.stepStartMs   = millis();
  g_mission.active        = true;
  g_mission.justStarted   = true;
  g_lastMissionStepIndex  = 0xFF;

  // Initialize relative-turn baseline to current IMU heading (0–360)
  mission_target_heading = imu_heading_deg;
  if (mission_target_heading < 0.0f)  mission_target_heading += 360.0f;
  if (mission_target_heading >= 360.0f) mission_target_heading -= 360.0f;

#if !MCEN_WAVESHARE_CAN
  sendMissionStart(m);
#endif
  robotSetMode(RobotMode::AUTO);

  if (DBG_MISC) {
    Serial.print(F("[MISSION] start id="));
    Serial.print((int)m);
    Serial.print(F(" name="));
    Serial.println(currentMissionName);
  }
}


// ======================================================
// Unified Drive Backend (ODrive / Stepper)
// ======================================================


static inline bool motorsAllowed()
{
    return robotModeIs(RobotMode::RC) ||
           robotModeIs(RobotMode::AUTO);
}


static inline void driveBegin()
{
#if ROBOT_USE_STEPPER
    stepperDrive.begin();
#else
    // No automatic closed-loop request on boot. Axis enable requires explicit arm/start.
#endif
}





// -----------------------------------------------------------------------------
// Drive intent capture (semantic only — no control effect)
// -----------------------------------------------------------------------------

static float g_intent_fwd  = 0.0f;
static float g_intent_turn = 0.0f;

static inline void recordDriveIntent(float vL, float vR)
{
    // Legacy intent convention is port positive, starboard negative for forward.
    // Gonzo polarity is handled only at the CAN boundaries.
    g_intent_fwd  = 0.5f * (vL - vR);
    g_intent_turn = 0.5f * (vL + vR);
}

// -----------------------------------------------------------------------------
// Unified drive backend (ODrive / Stepper)
//  - Accepts wheel velocities (rev/s)
//  - Converts as needed per backend
//  - Captures final commanded values for logging
// -----------------------------------------------------------------------------
static inline void driveSetVelocity(float vL, float vR)
{
#if MCEN_WAVESHARE_CAN
    const bool stopping = (vL == 0 && vR == 0 && (g_cmd_vL != 0 || g_cmd_vR != 0));
    if (!Stand::requested || (!stopping && millis() - Stand::lastWrite < 20)) return;
#endif
    // Record semantic intent (used by delta monitors)
    recordDriveIntent(vL, vR);

    // Capture wheel-space command
    g_cmd_vL = vL;
    g_cmd_vR = vR;

#if ROBOT_USE_STEPPER
    // Convert wheel velocities → forward / turn
    float fwd  = 0.5f * (vL + vR);
    float turn = 0.5f * (vL - vR);

    DriveCommand cmd {};
    cmd.enable         = true;
    cmd.emergency_stop = false;

    cmd.velocity = (int16_t)(fwd  * 1000.0f);
    cmd.turn     = (int16_t)(turn * 500.0f);

    // Capture backend command
    g_cmd_stepper_vel  = cmd.velocity;
    g_cmd_stepper_turn = cmd.turn;

    stepperDrive.update(cmd);
#else
#if MCEN_WAVESHARE_CAN
    if (!Stand::velocities(Stand::running ? vL : 0, Stand::running ? vR : 0, true) ||
        !Stand::pollLegacyEncoders(millis(), true)) {
        Stand::stop();
        robotSetMode(RobotMode::FAULT);
        if (g_mission.active) missionAbort(ABORT_CAN_FAULT);
    } else {
        Stand::lastWrite = millis();
    }
#else
    // ODrive backend (wheel velocities directly)
    odriveSetVelocity(mcp, vL, vR);
#endif
#endif
}




static inline void driveStop()
{
    g_cmd_vL = g_cmd_vR = 0;
    recordDriveIntent(0, 0);
#if ROBOT_USE_STEPPER
    DriveCommand cmd {};
    cmd.enable = false;          // fully disable steppers
    cmd.emergency_stop = false;
    stepperDrive.update(cmd);
#else
#if MCEN_WAVESHARE_CAN
    const bool firstFaultStop = robotIsFaulted() && !Stand::stopIssuedForFault;
    if (firstFaultStop) Stand::stopIssuedForFault=true;
    if (Stand::requested || Stand::holding || (!Stand::stopping &&
        (firstFaultStop || (Stand::startup.finished &&
        ((Stand::axes[0].seen && Stand::axes[0].state != AXIS_STATE_IDLE) ||
         (Stand::axes[1].seen && Stand::axes[1].state != AXIS_STATE_IDLE)))))) Stand::stop();
#else
    // Zero velocity request only. This does not disable torque.
    odriveSetVelocity(mcp, 0.0f, 0.0f);
#endif
#endif
}



static inline void driveTick()
{
#if ROBOT_USE_STEPPER
    stepperDrive.tick(millis());
    //updateVbat();
#else
#if MCEN_WAVESHARE_CAN
    Stand::pollVoltage(millis());
    Stand::pollIdleEncoders(millis());
    if (GonzoDrive::pollEncoders && Stand::startup.finished && Stand::startup.elapsed(millis()))
        odriveTask(mcp);
#else
    odriveTask(mcp);
#endif
#endif
}


// -----------------------------------------------------------------------------
// Unified fast/safe polling controller
// -----------------------------------------------------------------------------
static void updateOdrivePollingForAction(MissionAction action)
{
    switch (action)
    {
        // Movement-critical → FAST polling (50 Hz)
        case MissionAction::ACT_DRIVE_DIST:
        case MissionAction::ACT_TURN_TO_HEADING:
        case MissionAction::ACT_TURN_RELATIVE:
            odriveSetFastPolling(true);
            break;

        // Idle / non-motion → SLOW polling (20 Hz)
        case MissionAction::ACT_STOP:
        case MissionAction::ACT_WAIT_MS:
        case MissionAction::ACT_BUZZER:
        case MissionAction::ACT_ONESHOT:
        case MissionAction::ACT_NAV_WAYPOINT:
        case MissionAction::ACT_RELOCALIZE:
        case MissionAction::ACT_END:
        default:
            odriveSetFastPolling(false);
            break;
    }
}

// =====================================================================
// One-shot concrete helpers
// =====================================================================

static void oneshot_setImuRateFast()
{
    uint8_t mode = 1;
    muppet_can_send(mcp, CAN_IMU_CAST_FAST, &mode, 1);
}

static void oneshot_setImuRateNormal()
{
    uint8_t mode = 0;
    muppet_can_send(mcp, CAN_IMU_CAST_FAST, &mode, 1);
}

static void oneshot_buzzerPip()
{
    uint8_t tone = 1;
    muppet_can_send(mcp, CAN_BUZZER_COMMAND, &tone, 1);
}

static void oneshot_buzzerSuccess()
{
    uint8_t tone = 2;
    muppet_can_send(mcp, CAN_BUZZER_COMMAND, &tone, 1);
}

static void oneshot_buzzerError()
{
    uint8_t tone = 9;
    muppet_can_send(mcp, CAN_BUZZER_COMMAND, &tone, 1);
}

static void oneshot_ledStatusOk()   { /* hook OLED/TWIST if desired */ }
static void oneshot_ledStatusWarn() { /* hook OLED/TWIST if desired */ }
static void oneshot_ledStatusError(){ /* hook OLED/TWIST if desired */ }

static void oneshot_requestVbatOnce()
{
    // Gonzo standby voltage is scheduled by driveTick.
}


// ============================================================
// v0.3 Navigation + Relocalization Stubs
//  (runtime-gated by ROBOT_HAS_NAV_GPS at mission selection)
// ============================================================
void navControllerBegin(float lat, float lon)
{
  if (DBG_MISC) {
    Serial.print(F("[NAV] Begin waypoint: lat="));
    Serial.print(lat, 6);
    Serial.print(F(" lon="));
    Serial.println(lon, 6);
  }
}

bool navControllerTick()
{
  return false;   // stub
}

void relocalizePose()
{
  if (DBG_MISC) {
    Serial.println(F("[NAV] RelocalizePose() stub called"));
  }
}


// ============================================================
// Debug Helper Helper
// ============================================================

static uint32_t last_rc300_ms = 0;
static uint32_t last_302_ms   = 0;

static void dbgPrintHex(const uint8_t *data, uint8_t len)
{
    for (uint8_t i = 0; i < len; i++) {
        if (data[i] < 0x10) Serial.print('0');
        Serial.print(data[i], HEX);
        if (i != len - 1) Serial.print(' ');
    }
}


// ============================================================
// v0.9a Acceleration Helper
// ============================================================
static float stepWithAccel(float current, float target, float rate, float dt)
{
  float maxDelta = rate * dt;
  float delta    = target - current;

  if (delta >  maxDelta) delta =  maxDelta;
  if (delta < -maxDelta) delta = -maxDelta;

  return current + delta;
}

// -----------------------------------------------------------------------------
// Forward collision governor (ToF + per-step collision mode)
//
// RESPONSIBILITIES:
//   - Inspect FRONT ToF distance ONLY
//   - Modify vL / vR IN-PLACE (intent space)
//   - Signal mission aborts when required
//
// ARCHITECTURE RULES:
//   * MUST NOT call driveSetVelocity()
//   * MUST NOT call driveStop()
//   * MUST NOT assume authority
//   * Returning false means: caller MUST return early
// -----------------------------------------------------------------------------
static bool applyCollisionGovernor(const MissionStep &step, uint32_t now,
                                   float &vL, float &vR)
{
    // ----------------------------------------------------------
    // No collision policy for this step → nothing to do
    // ----------------------------------------------------------
    if (step.collisionMode == CollisionMode::COLLISION_NONE)
        return true;

    // ----------------------------------------------------------
    // ToF freshness check
    // ----------------------------------------------------------
    const bool tofFresh =
        tof_front_valid &&
        (tof_front_last_ms != 0) &&
        ((now - tof_front_last_ms) <= TOF_FRONT_STALE_MS);

    if (!tofFresh || !rangeReady(now)) {
        captureGate(6,ABORT_SENSOR_LOSS,now,uint8_t(MotionAuthority::NONE),255);
        missionAbort(ABORT_SENSOR_LOSS);
        return false;
    }
    const uint16_t d = tof_front_mm;
    // ----------------------------------------------------------
    // Collision mode handling
    // ----------------------------------------------------------
    switch (step.collisionMode)
    {
        // ======================================================
        // SOFT STOP
        // ======================================================
        case CollisionMode::COLLISION_SOFT_STOP:
        {
            if (d <= TOF_HARD_STOP_MM)
            {
                vL = 0.0f;
                vR = 0.0f;

            #if DBG_MISC
                Serial.printf("[COLL GOV] HARD STOP d=%u\n", d);
            #endif

                missionAbort(ABORT_COLLISION);
                return false;
            }

            if (d < TOF_SOFT_ZONE_MM)
            {
                const float vL_in = vL;
                const float vR_in = vR;

                float t =
                    (float)(d - TOF_HARD_STOP_MM) /
                    (float)(TOF_SOFT_ZONE_MM - TOF_HARD_STOP_MM);

                if (t < 0.10f) t = 0.10f;
                if (t > 1.0f)  t = 1.0f;

                vL *= t;
                vR *= t;

            #if DBG_MISC
                if (t < 0.99f)
                {
                    Serial.printf(
                        "[COLL GOV] SOFT scale=%.2f d=%u vL=%.3f→%.3f vR=%.3f→%.3f\n",
                        t, d,
                        vL_in, vL,
                        vR_in, vR
                    );
                }
            #endif
            }
            break;
        }

        // ======================================================
        // CONTACT CREEP
        // ======================================================
        case CollisionMode::COLLISION_CONTACT_CREEP:
        {
            if (d < TOF_CREEP_ZONE_MM)
            {
                const float vL_in = vL;
                const float vR_in = vR;

                float t =
                    (float)(d - TOF_HARD_STOP_MM) /
                    (float)(TOF_CREEP_ZONE_MM - TOF_HARD_STOP_MM);

                if (t < 0.10f) t = 0.10f;
                if (t > 0.40f) t = 0.40f;

                vL *= t;
                vR *= t;

            #if DBG_MISC
                Serial.printf(
                    "[COLL GOV] CREEP scale=%.2f d=%u vL=%.3f→%.3f vR=%.3f→%.3f\n",
                    t, d,
                    vL_in, vL,
                    vR_in, vR
                );
            #endif
            }
            break;
        }

        // ======================================================
        // STOP AND AVOID
        // ======================================================
        case CollisionMode::COLLISION_STOP_AND_AVOID:
        {
            if (d <= TOF_SOFT_ZONE_MM)
            {
                vL = 0.0f;
                vR = 0.0f;

                uint8_t b = 1;
                muppet_can_send(mcp, CAN_STALL_AVOIDANCE_EVENT, &b, 1);

            #if DBG_MISC
                Serial.printf("[COLL GOV] STOP+AVOID d=%u\n", d);
            #endif

                missionAbort(ABORT_COLLISION);
                return false;
            }
            break;
        }

        default:
            break;
    }

    return true;
}

// ============================================================
// Compute Steering Bias Using Bubble Map
// +1.0 = turn left
// -1.0 = turn right
// ============================================================
float bubbleAvoidanceSteeringBias()
{
    int cx0 = BM_CENTER;
    int cy0 = BM_CENTER;

    // Convert arc width to cells
    int side_cells = (int)(AVOID_ARC_WIDTH_M / BM_RES_M);

    float left_score = 0;
    float right_score = 0;

    // Scan forward wedge
    for (int dy = 1; dy <= BM_RADIUS_CELLS; dy++)
    {
        float y_m = dy * BM_RES_M;
        if (y_m > AVOID_FRONT_LOOK_M) break;

        for (int dx = -side_cells; dx <= side_cells; dx++)
        {
            int cx = cx0 + dx;
            int cy = cy0 + dy;

            BMCell c = bm_getCell(cx, cy);

            if (c == BM_FREE)
            {
                if (dx < 0) left_score += 1.0f;
                if (dx > 0) right_score += 1.0f;
            }
            else if (c == BM_OCCUPIED)
            {
                // Penalize obstacles
                if (dx < 0) left_score -= 2.0f;
                if (dx > 0) right_score -= 2.0f;
            }
        }
    }

    float diff = (right_score - left_score);
    return diff * AVOID_STEER_GAIN;  // positive = steer left
}

// ============================================================
// External Control (Sentinel Engine v0.1 framework)
// ============================================================


static ExternalMode g_externalMode = ExternalMode::EXT_NONE;
static float g_externalSpeed = 0.0f;
static float g_externalHeadingDeg = 0.0f;

static uint16_t activeFrontSoftZone() {
#if MCEN_WAVESHARE_CAN
    if (g_mission.active && currentMission == MISSION_TEST) return TEST_FRONT_CLEARANCE_MM;
#endif
    return TOF_SOFT_ZONE_MM;
}
static bool sentinelShouldEngage(uint32_t now)
{
    if (!tof_front_valid) return false;
    if ((now - tof_front_last_ms) > TOF_FRONT_STALE_MS) return false;

    return tof_front_mm <= activeFrontSoftZone();
}


static void sentinel_begin(ExternalMode mode, float p1, float p2)
{
    g_externalMode = mode;

    switch (mode)
    {
        case ExternalMode::EXT_SPEED_HEADING:
            g_externalSpeed      = p1;   // forward speed (rev/s)
            g_externalHeadingDeg = p2;   // desired heading (deg)
            break;

        default:
            break;
    }

    // Placeholder — later we initialize bubble-map, trackers, etc.
    if (DBG_MISC) {
        Serial.print(F("[EXT] begin mode="));
        Serial.println((int)mode);
    }
}


// -----------------------------------------------------------------------------
// Sentinel Engine — Persistent State
// -----------------------------------------------------------------------------


static bool sentinelAllowedForMission(const MissionStep& step)
{
    switch (step.action) {
        case MissionAction::ACT_DRIVE_DIST:
        case MissionAction::ACT_WALL_FOLLOW:
        case MissionAction::ACT_WAIT_MS:
            return true;

        // Missions that intentionally contact or probe
        case MissionAction::ACT_MOVE_TO_BUMP:
            return false;

        default:
            return true;
    }
}



static void onAuthorityTransition(MotionAuthority from, MotionAuthority to)
{
    if (to == MotionAuthority::SENTINEL)
    {
        // Snapshot last commanded wheel speeds
        g_sen_cmd_vL = g_cmd_vL;
        g_sen_cmd_vR = g_cmd_vR;
    }
}

static SentinelOutcome g_sentinelOutcome     = SentinelOutcome::NONE;
static SentinelOutcome g_lastSentinelOutcome = SentinelOutcome::NONE;


SentinelResult sentinel_tick()
{
    SentinelResult r{};
    r.done = true;
    r.vL   = 0.0f;
    r.vR   = 0.0f;

    const uint32_t now = millis();

    SentinelPhase  nextPhase = SentinelPhase::IDLE;
    SentinelReason curReason = SentinelReason::NONE;

    // ----------------------------------------------------------
    // TEMP intent (wheel-space; applied once at the end)
    // ----------------------------------------------------------
    bool  intentActive = false;
    float intent_vL    = 0.0f;
    float intent_vR    = 0.0f;

    // ----------------------------------------------------------
    // Sentinel applies ONLY during AUTO
    // ----------------------------------------------------------
    if (robotModeIs(RobotMode::AUTO))
    {
        // ------------------------------------------------------
        // ToF freshness (telemetry only — NOT gating control)
        // ------------------------------------------------------
        const bool front_fresh =
            tof_front_valid &&
            tof_front_last_ms &&
            (now - tof_front_last_ms) <= TOF_FRONT_STALE_MS;

        const bool left_fresh =
            tof_left_valid &&
            ir_left_last_ms &&
            (now - ir_left_last_ms) <= TOF_FRONT_STALE_MS;

        const bool right_fresh =
            tof_right_valid &&
            ir_right_last_ms &&
            (now - ir_right_last_ms) <= TOF_FRONT_STALE_MS;

        // ------------------------------------------------------
        // CAN warning: stale ToF (rate-limited, non-authoritative)
        // ------------------------------------------------------
        static uint32_t last_warn_ms = 0;
        if (now - last_warn_ms > 1000)
        {
            last_warn_ms = now;

            uint8_t warn = 0;
            if (!front_fresh) warn |= (uint8_t)MissionWarning::FRONT_TOF_STALE;
            if (!left_fresh)  warn |= (uint8_t)MissionWarning::LEFT_TOF_STALE;
            if (!right_fresh) warn |= (uint8_t)MissionWarning::RIGHT_TOF_STALE;

            if (warn)
                muppet_can_send(mcp, CAN_MISSION_WARNING, &warn, 1);
        }

        // ------------------------------------------------------
        // BUMPER — absolute stop
        // ------------------------------------------------------
        if (bumperTriggered)
        {
            intentActive = true;
            intent_vL    = 0.0f;
            intent_vR    = 0.0f;

            nextPhase = SentinelPhase::BUMPER_STOP;
            curReason = SentinelReason::BUMPER_TRIGGERED;
        }
        // ------------------------------------------------------
        // FRONT ToF governs Sentinel engagement
        // ------------------------------------------------------
        else if (front_fresh)
        {
            const uint16_t d = tof_front_mm;

            if (d <= activeFrontSoftZone())
            {
                const bool hard = (d <= TOF_HARD_STOP_MM);

                intentActive = true;
                nextPhase    = hard ? SentinelPhase::HARD_STOP
                                    : SentinelPhase::SOFT_LIMIT;

                curReason    = hard ? SentinelReason::TOF_HARD_STOP
                                    : SentinelReason::TOF_SOFT_LIMIT;

                // ----------------------------------------------
                // Wall-follow hysteresis gate (unchanged)
                // ----------------------------------------------
                bool wallHealthy =
                    g_wall_follow_active &&
                    (g_wall_follow_confidence >= SENT_WALL_BLOCK_CONF);

                if (!hard && wallHealthy)
                {
                    if (!g_sent_block_start_ms)
                        g_sent_block_start_ms = now;

                    if ((now - g_sent_block_start_ms) < SENT_BLOCK_HOLD_MS)
                    {
                        intentActive = false;
                        nextPhase    = SentinelPhase::IDLE;
                    }
                }
                else
                {
                    g_sent_block_start_ms = 0;
                }

                // Sentinel may reduce an existing request, never originate escape motion.
                const float scale = hard ? 0.0f :
                    float(d - TOF_HARD_STOP_MM) / (activeFrontSoftZone() - TOF_HARD_STOP_MM);
                intent_vL = g_intent_mission.vL * scale;
                intent_vR = g_intent_mission.vR * scale;
            }
        }
    }

    // ----------------------------------------------------------
    // APPLY intent
    // ----------------------------------------------------------
    if (intentActive)
    {
        r.done = false;
        r.vL   = intent_vL;
        r.vR   = intent_vR;
        g_last_sentinel_ms = now;
    }

    // ----------------------------------------------------------
    // Phase transitions (edge-triggered)
    // ----------------------------------------------------------
    if (nextPhase != g_sentinelPhase)
    {
        g_lastSentinelPhase = g_sentinelPhase;
        g_sentinelPhase     = nextPhase;

        uint8_t ev = (uint8_t)g_sentinelPhase;
        muppet_can_send(mcp, CAN_SENTINEL_EVENT, &ev, 1);

        if (g_sentinelPhase == SentinelPhase::IDLE)
        {
            g_sentinelSteerFilt    = 0.0f;
            g_sent_block_start_ms = 0;
        }
    }

    // ----------------------------------------------------------
    // Sentinel reason semantic (edge-triggered)
    // ----------------------------------------------------------
    if (curReason != g_lastSentinelReason)
    {
        if (curReason != SentinelReason::NONE)
        {
            sendSentinelReasonOnce(
                curReason,
                (uint8_t)nextPhase,
                (uint8_t)min<uint16_t>(tof_front_mm / 50, 255)
            );
        }
        g_lastSentinelReason = curReason;
    }

    return r;
}


// -----------------------------------------------------------------------------
// Mission Engine Tick (Phase 1 refactor, behavior-preserving)
// -----------------------------------------------------------------------------
static void missionTick()
{
    if (!g_mission.active) return;
#if MCEN_WAVESHARE_CAN
    if (currentMission==MISSION_TEST && testRange.near) { Stand::report(1,1); missionAbort(ABORT_COLLISION); return; }
    if (testArming()) {
        const uint32_t t=millis();
        missionSetIntent(0,0);
        if (!testArmingSafe(t)) abortTestArming(t);
        return;
    }
    if (currentMission==MISSION_TEST && Stand::running && g_stepRT.started) {
        const uint32_t t=millis();
        // A simultaneous range pause cannot extend the speed-recovery deadline.
        if (standTurn.speedRecoveryExpired(t)) {
            captureGate(10,ABORT_OVERSHOOT,t,uint8_t(MotionAuthority::NONE),
                        uint8_t(GonzoStandTurn::OverspeedTimeout));
            robotSetMode(RobotMode::FAULT);
            missionAbort(ABORT_OVERSHOOT);
            return;
        }
        beginTestRangePause(t);
        if (testRangePause.active) {
            missionSetIntent(0,0);
            if (!testPauseSafe(t)) {
                abortTestPause(7,t);
                return;
            }
            // Continue positional, velocity, encoder and deadline supervision
            // while held at zero. Never let a range pause extend overspeed grace.
            float ignoredL=0, ignoredR=0;
            const bool wasSpeedRecovery=standTurn.speedRecoveryActive;
            const auto result=standTurn.tick(t,encoderPos_L,encoderPos_R,encoderVel_L,encoderVel_R,
                enc1_last_ms,enc2_last_ms,ignoredL,ignoredR,true);
            if (result!=GonzoStandTurn::Running) {
                const auto reason=result==GonzoStandTurn::Timeout?ABORT_TIMEOUT:
                    (result==GonzoStandTurn::Overshoot || result==GonzoStandTurn::OverspeedTimeout)?ABORT_OVERSHOOT:
                    result==GonzoStandTurn::Rollback?ABORT_ODOMETRY_ERROR:ABORT_ENCODER_FEEDBACK_LOSS;
                captureGate(10,reason,t,uint8_t(MotionAuthority::NONE),uint8_t(result));
                robotSetMode(RobotMode::FAULT); missionAbort(reason); return;
            }
            if (wasSpeedRecovery!=standTurn.speedRecoveryActive) {
                speedRecoveryStagePending=standTurn.speedRecoveryActive?15:16;
                speedRecoveryDetail=standTurn.speedRecoveryMask;
            }
            if (!testRangePause.settling && testRange.clear(t)) {
                testRangePause.recovered(t,testRange,enc1_last_ms,enc2_last_ms);
                Stand::report(19);
            }
            if (!testRangePause.freshPair(enc1_last_ms,enc2_last_ms) ||
                !Stand::stationary(t) || standTurn.speedRecoveryActive) return;
            // Same mission, original time and distance; fresh paired stationary feedback.
            testRangePause.reset(); rangePauseReportPending=false;
            standTurn.resumeRamp(t);
            Stand::report(13);
        }
    }
#endif
    const uint32_t readyNow=millis();
    if (!robotModeIs(RobotMode::AUTO) || !motionReady(readyNow)) {
#if MCEN_WAVESHARE_CAN
        if (beginTestRangePause(readyNow)) {
            if (!testPauseSafe(readyNow)) abortTestPause(7,readyNow);
            return;
        }
#endif
        const auto reason=readinessReason(readyNow);
        captureGate(8,reason,readyNow,uint8_t(MotionAuthority::NONE),255);
        missionAbort(reason);
        return;
    }
    missionSetIntent(0, 0);
#if MCEN_WAVESHARE_CAN
    if (testRange.near) {
        Stand::report(1,1); missionAbort(ABORT_COLLISION); return;
    }
#endif

    // ---------------------------------------------------------
#if MCEN_WAVESHARE_CAN
    if (!Stand::running) return; // wait for BOTH fresh closed-loop heartbeats
#endif
    // Step metadata
    // ---------------------------------------------------------
    const MissionStep &step = g_mission.steps[g_mission.index];

    uint32_t now     = millis();
    uint32_t elapsed = now - g_mission.stepStartMs;

    // ---------------------------------------------------------
    // Detect first tick of step
    // ---------------------------------------------------------
    bool firstTick = false;
    
    if (g_mission.justStarted)
    {
        g_mission.justStarted = false;
        firstTick = true;

        // --- STEP START (diagnostic) ---
        g_stepRT.started = true;
        //g_stepRT.ended   = false;
        g_stepRT.completed = false;
        g_stepRT.startMs = now;

        sendMissionStepStart(g_mission.index, step);

        mission_allows_sentinel = sentinelAllowedForMission(step);

        Serial.printf(
            "[MISSION] STEP START #%u action=%s param=%.2f param2=%.2f dur=%ums\n",
            g_mission.index,
            missionActionToStr(step.action),
            step.param,
            step.param2,
            step.durationMs
        );

        if (DBG_TASKS) {
            Serial.print(F("[MISSION] step #"));
            Serial.print(g_mission.index);
            Serial.print(F(" action="));
            Serial.println((int)step.action);
        }
    }
    // ---------------------------------------------------------
    // Update ODrive polling based on action
    // ---------------------------------------------------------
    updateOdrivePollingForAction(step.action);

    const bool turn = step.action == MissionAction::ACT_TURN_RELATIVE ||
                      step.action == MissionAction::ACT_TURN_TO_HEADING;
    const bool travel = step.action == MissionAction::ACT_DRIVE_DIST ||
                        step.action == MissionAction::ACT_WALL_FOLLOW;
    if ((turn || travel) && (!headingAt || now - headingAt > IMU_TIMEOUT_MS)) {
        captureGate(9,ABORT_SENSOR_LOSS,now,uint8_t(MotionAuthority::NONE),255);
        missionAbort(ABORT_SENSOR_LOSS);
        return;
    }
    if ((turn || travel) && elapsed >= (step.durationMs ? step.durationMs : (turn ? 15000u : 60000u))) {
        missionAbort(ABORT_TIMEOUT);
        return;
    }

    // ---------------------------------------------------------
    // Stall detection
    // ---------------------------------------------------------
    if (g_odrive_stalled)
    {
        switch (step.stallPolicy)
        {
            case StallPolicy::STALL_IGNORE:
                break;

            case StallPolicy::STALL_ABORT:
                Serial.println(F("[MISSION] Stall → ABORT"));

                missionAbort(ABORT_STALL);
                return;

            case StallPolicy::STALL_AVOID:
                Serial.println(F("[MISSION] Stall → AVOIDANCE"));
                {
                    uint8_t b = 1;
                    muppet_can_send(mcp, CAN_STALL_AVOIDANCE_EVENT, &b, 1);
                }

                missionAbort(ABORT_STALL);
                return;
        }
    }

    // ======================================================================
    //                        STEP ACTION DISPATCHER
    // ======================================================================
    switch (step.action)
    {
        // ---------------------------------------------------------
        case MissionAction::ACT_DRIVE_FWD_TIME:
        {
#if MCEN_WAVESHARE_CAN
            static bool odometerWarned=false;
            static uint32_t lastOdomWarning=0;
            if (firstTick) {standTurn.begin(now, encoderPos_L, encoderPos_R); odometerWarned=false;}
            float left = 0, right = 0;
            if (testRange.near) {
                missionAbort(ABORT_COLLISION);
                return;
            }
            const bool wasSpeedRecovery=standTurn.speedRecoveryActive;
            const bool rangeHeld=testHoldAllowed(now);
            if (rangeHeld) standTurn.holding=false;
            const auto result = standTurn.tick(now, encoderPos_L, encoderPos_R,
                encoderVel_L, encoderVel_R, enc1_last_ms, enc2_last_ms, left, right);
            if (rangeHeld) standTurn.holding=false;
            if (result==GonzoStandTurn::Running && wasSpeedRecovery!=standTurn.speedRecoveryActive) {
                speedRecoveryStagePending=standTurn.speedRecoveryActive?15:16;
                speedRecoveryDetail=standTurn.speedRecoveryMask;
            }
            if (result==GonzoStandTurn::Running && standTurn.odometerWarning) {
                if (!odometerWarned || now-lastOdomWarning>=1000) {
                    const uint8_t warn=uint8_t(MissionWarning::ODOMETER_WARNING);
                    muppet_can_send(mcp,CAN_MISSION_WARNING,&warn,1);
                    lastOdomWarning=now;
                }
                odometerWarned=true;
            } else odometerWarned=false;
            if (result == GonzoStandTurn::Complete) {
                Serial.printf("[TEST] settled: port %.3f starboard %.3f turns\n",
                    encoderPos_L-standTurn.startL, encoderPos_R-standTurn.startR);
                mission_allows_sentinel = false;
                if (!Stand::establishHold(now,false)) {
                    Stand::stop();
                    robotSetMode(RobotMode::FAULT);
                    missionAbort(ABORT_CAN_FAULT);
                } else {
                    Stand::report(7);
                    missionAbort(ABORT_END_OF_MISSION);
                }
                return;
            }
            if (result != GonzoStandTurn::Running) {
                Serial.printf("[TEST] abort result=%d\n", int(result));
                const auto reason=result==GonzoStandTurn::Timeout?ABORT_TIMEOUT:
                    (result==GonzoStandTurn::Overshoot || result==GonzoStandTurn::OverspeedTimeout)?ABORT_OVERSHOOT:
                    result==GonzoStandTurn::Rollback?ABORT_ODOMETRY_ERROR:ABORT_ENCODER_FEEDBACK_LOSS;
                captureGate(10,reason,now,uint8_t(MotionAuthority::NONE),uint8_t(result));
                robotSetMode(RobotMode::FAULT);
                missionAbort(reason);
                return;
            }
            missionSetIntent(left, -right);
#else
            float vCmd = step.param;
            float vL = vCmd;
            float vR = -vCmd;

            if (!applyCollisionGovernor(step, now, vL, vR))
                return;

            missionSetIntent(vL, vR);

            if (step.durationMs > 0 && elapsed >= step.durationMs) {
                missionSetIntent(0.0f, 0.0f);
                completeMissionStep(now, StepEndReason::COMPLETED);
            }
#endif
            break;
        }

        // ---------------------------------------------------------
        case MissionAction::ACT_WAIT_MS:
        {
            missionSetIntent(0.0f, 0.0f);
            if (!firstTick && elapsed >= (step.durationMs ? step.durationMs : (uint32_t)step.param))
                completeMissionStep(now, StepEndReason::COMPLETED);
            break;
        }

        // ---------------------------------------------------------
        case MissionAction::ACT_ONESHOT:
        {
            if (firstTick) {
                if (!missionDoOneShot((uint8_t)step.param)) missionAbort(ABORT_UNKNOWN);
                return;
            }
            completeMissionStep(now, StepEndReason::COMPLETED);
            break;
        }

                // ---------------------------------------------------------
        case MissionAction::ACT_DRIVE_DIST:
        {
            const float rev_to_m = ROBOT.mm_per_turn / 1000.0f;

            if (firstTick)
            {
                mission_start_rev  = 0.5f * (encoderPos_L + encoderPos_R);
                mission_target_rev = mission_start_rev + (step.param / rev_to_m);
            }

            float currentRev  = 0.5f * (encoderPos_L + encoderPos_R);
            float remaining_m = (mission_target_rev - currentRev) * rev_to_m;

            if (fabsf(remaining_m) < 0.02f)
            {
                missionSetIntent(0.0f, 0.0f);
                if (!firstTick) completeMissionStep(now, StepEndReason::COMPLETED);
                break;
            }

            // -----------------------------------------------------
            // Speed selection
            // param2 = optional speed scale (0.0 → default = 1.0)
            // -----------------------------------------------------
            float speedScale =
                (step.param2 > 0.01f) ? step.param2 : 1.0f;

            if (remaining_m * step.param < 0) {
                missionAbort(ABORT_OVERSHOOT);
                return;
            }
            speedScale = constrain(speedScale, 0.1f, 1.0f);
            float vCmd = copysignf(ROBOT.max_speed_rev * speedScale, remaining_m);

            // -----------------------------------------------------
            // Heading correction (unchanged)
            // -----------------------------------------------------
            float steer = 0.0f;
            if (b_headingCorrection)
            {
                float err = mission_target_heading - imu_heading_deg;
                if (err > 180.0f)  err -= 360.0f;
                if (err < -180.0f) err += 360.0f;
                steer = constrain(ROBOT.heading_kp * err, -0.25f, 0.25f);
            }

            float vL = vCmd + steer;
            float vR = -(vCmd - steer);

            if (!applyCollisionGovernor(step, now, vL, vR))
                return;

            missionSetIntent(vL, vR);
            break;
        }

        // ---------------------------------------------------------
        case MissionAction::ACT_TURN_RELATIVE:
        case MissionAction::ACT_TURN_TO_HEADING:
        {
            const bool relative = step.action == MissionAction::ACT_TURN_RELATIVE;
            static float previousHeading, remainingTurn;
            if (firstTick) {
                previousHeading = imu_heading_deg;
                remainingTurn = step.param;
                const float base = relative ? imu_heading_deg : 0;
                mission_target_heading = fmodf(base + step.param + 360.0f, 360.0f);
            }
            float err = remainderf(mission_target_heading - imu_heading_deg, 360.0f);
            if (relative) {
                // Preserve the requested sign across north and at the 180-degree tie.
                remainingTurn -= remainderf(imu_heading_deg - previousHeading, 360.0f);
                previousHeading = imu_heading_deg;
                err = remainingTurn;
            }

            if (fabsf(err) < 2.0f) {
                missionSetIntent(0.0f, 0.0f);
                if (!firstTick) completeMissionStep(now, StepEndReason::COMPLETED);
                break;
            }

            float turn = constrain(err * 0.010f, -0.25f, 0.25f);
            missionSetIntent(turn, turn);
            break;
        }

        // ---------------------------------------------------------
        // ACT_WALL_FOLLOW  (FULL PATCH — WALL-END SAFE)
        //  - Forward-biased wall follow
        //  - Never reverses wheels
        //  - Deadband + damping
        //  - Steering scaled by speed
        //  - Yaw sanity abort
        //  - Wall-end success ONLY on sustained distance-out
        //  - Explicit failure reason counters
        // ---------------------------------------------------------
        case MissionAction::ACT_WALL_FOLLOW:
        {
            const bool  followRight = (step.param2 > 0.0f);
            const float target_mm   = fabsf(step.param2);
            const float travel_m    = step.param;

            // Persistent locals
            static float steer_filt        = 0.0f;
            static float start_heading_deg = 0.0f;
            static float conf_filt         = 0.0f;

            // Failure / diagnostic counters
            static uint16_t fail_invalid   = 0;
            static uint16_t fail_tooClose  = 0;
            static uint16_t fail_tooFar    = 0;

            // Wall-end detection (CRITICAL FIX)
            static uint8_t wallTooFarCount = 0;
            static uint8_t wallInvalidCount = 0;
            static uint8_t wallValidCount   = 0;

            // Tunables (explicit + readable)
            static constexpr uint8_t WALL_END_CONFIRM_COUNT    = 6;   // ~300 ms
            static constexpr uint8_t WALL_INVALID_ABORT_COUNT  = 20;  // ~1 s

            // -----------------------------------------------------
            // First tick init
            // -----------------------------------------------------
            if (firstTick)
            {
                mission_start_rev   = 0.5f * (encoderPos_L + encoderPos_R);
                desired_wall_mm     = target_mm;

                wallInvalidCount    = 0;
                wallValidCount      = 0;
                wallTooFarCount     = 0;
                wallLockSent        = false;

                steer_filt          = 0.0f;
                conf_filt           = 0.0f;
                start_heading_deg   = imu_heading_deg;

                fail_invalid        = 0;
                fail_tooClose       = 0;
                fail_tooFar         = 0;
            }

            g_wall_follow_active  = true;
            g_wall_follow_last_ms = now;

            // -----------------------------------------------------
            // Distance-based exit
            // -----------------------------------------------------
            const float rev_to_m   = ROBOT.mm_per_turn / 1000.0f;
            const float cur_rev    = 0.5f * (encoderPos_L + encoderPos_R);
            const float traveled_m = (cur_rev - mission_start_rev) * rev_to_m;

            if (travel_m > 0.0f && traveled_m >= travel_m)
            {
                g_wall_follow_active     = false;
                g_wall_follow_confidence = 0.0f;

                missionSetIntent(0.0f, 0.0f);
                completeMissionStep(now, StepEndReason::COMPLETED);
                break;
            }

            // -----------------------------------------------------
            // Yaw sanity guard
            // -----------------------------------------------------
            const float yaw_delta =
                fabsf(angleDiffDeg(imu_heading_deg, start_heading_deg));

            static constexpr float WALL_YAW_ABORT_DEG = 60.0f;

            if (yaw_delta > WALL_YAW_ABORT_DEG)
            {
                g_wall_follow_active     = false;
                g_wall_follow_confidence = 0.0f;

                missionSetIntent(0.0f, 0.0f);

                missionAbort(ABORT_HEADING_SANITY);
                return;
            }

            // -----------------------------------------------------
            // Wall sensor selection
            // -----------------------------------------------------
            const float wall_mm = followRight ? ir_right_mm    : ir_left_mm;
            const bool  wall_ok = followRight ? ir_right_valid : ir_left_valid;
            const uint32_t sample = followRight ? ir_right_last_ms : ir_left_last_ms;
            if (!wall_ok || now - sample > IR_TIMEOUT_MS || wall_mm <= 0 || wall_mm >= 65535) {
                captureGate(11,ABORT_SENSOR_LOSS,now,uint8_t(MotionAuthority::NONE),255);
                missionAbort(ABORT_SENSOR_LOSS);
                return;
            }

            const bool wall_too_close = wall_mm < MIN_WALL_MM;
            const bool wall_too_far   = wall_mm > MAX_WALL_MM;

            // -----------------------------------------------------
            // Wall validity & end detection (FIXED LOGIC)
            // -----------------------------------------------------
            if (wall_too_far)
            {
                wallTooFarCount++;
                wallInvalidCount = 0;
                wallValidCount   = 0;
                fail_tooFar++;

                if (wallTooFarCount >= WALL_END_CONFIRM_COUNT)
                {
                    g_wall_follow_active     = false;
                    g_wall_follow_confidence = 0.0f;

                    missionSetIntent(0.0f, 0.0f);

                    if (step.flags & STEP_FLAG_WALL_END_IS_SUCCESS)
                        completeMissionStep(now, StepEndReason::COMPLETED);
                    else
                    {

                        missionAbort(ABORT_TARGET_LOSS);
                    }
                    return;
                }

                // Confirming wall end → creep forward
                missionSetIntent(0, 0);
                break;
            }
            else if (wall_too_close)
            {
                wallInvalidCount++;
                wallValidCount  = 0;
                wallTooFarCount = 0;
                fail_tooClose++;

                missionSetIntent(0, 0);
                break;
            }
            else
            {
                // Wall valid and in-range
                wallInvalidCount = 0;
                wallTooFarCount  = 0;

                if (wallValidCount < 255) wallValidCount++;

                if (!wallLockSent && wallValidCount >= WALL_VALID_REQUIRED)
                {
                    sendSentinelEvent(SentinelEvent::WALL_LOCK_ACQUIRED);
                    wallLockSent = true;
                }
            }

            // -----------------------------------------------------
            // Wall error with deadband
            // -----------------------------------------------------
            float error_mm = wall_mm - desired_wall_mm;
            if (fabsf(error_mm) < WALL_ERROR_DEADBAND_MM)
                error_mm = 0.0f;

            // -----------------------------------------------------
            // Steering computation
            // -----------------------------------------------------
            float steer = WALL_KP * error_mm;
            steer = constrain(steer, -WALL_MAX_TURN_REV, WALL_MAX_TURN_REV);

            const float fwd = WALL_FWD_REV;

            steer_filt += (steer - steer_filt) * 0.30f;
            steer = steer_filt;

            // -----------------------------------------------------
            // Wheel mapping (ABSOLUTE NO REVERSE)
            // -----------------------------------------------------
            float vL = fwd + steer;
            float vR = fwd - steer;

            static constexpr float MIN_FWD = 0.10f;
            vL = max(vL, MIN_FWD);
            vR = max(vR, MIN_FWD);

            if (!applyCollisionGovernor(step, now, vL, vR))
                return;

            missionSetIntent(vL, -vR);

            // -----------------------------------------------------
            // Wall-follow confidence (semantic)
            // -----------------------------------------------------
            float err_ok_c   = 1.0f - constrain(fabsf(error_mm) / 50.0f, 0.0f, 1.0f);
            float yaw_ok_c   = 1.0f - constrain(yaw_delta / WALL_YAW_ABORT_DEG, 0.0f, 1.0f);
            float steer_ok_c = 1.0f - constrain(fabsf(steer) / WALL_MAX_TURN_REV, 0.0f, 1.0f);

            float conf =
                (wallValidCount > 0 ? 1.0f : 0.0f) *
                err_ok_c *
                yaw_ok_c *
                steer_ok_c;

            conf_filt += (conf - conf_filt) * 0.20f;
            g_wall_follow_confidence = conf_filt;

        #if DBG_WALL_FOLLOW
            static uint32_t last_dbg_ms = 0;
            if (now - last_dbg_ms > 200)
            {
                last_dbg_ms = now;
                Serial.printf(
                    "[WALL] mm=%.1f ok=%u inv=%u far=%u | fail inv=%u lo=%u hi=%u | err=%.1f yaw=%.1f steer=%.3f conf=%.2f\n",
                    wall_mm,
                    wall_ok,
                    wallInvalidCount,
                    wallTooFarCount,
                    fail_invalid,
                    fail_tooClose,
                    fail_tooFar,
                    error_mm,
                    yaw_delta,
                    steer,
                    g_wall_follow_confidence
                );
            }
        #endif

            break;
        }

        // ---------------------------------------------------------
        case MissionAction::ACT_STOP:
        {
            missionSetIntent(0.0f, 0.0f);
            //missionSetIntent(0.0f, 0.0f);
            mission_allows_sentinel = false;   // explicit clamp
            #if ROBOT_USE_STEPPER
            // Steppers latch velocity; force STOP to hardware
            stepperDrive.forceDirty();
            #endif
            if (elapsed >= 150)
                completeMissionStep(now, StepEndReason::COMPLETED);
            break;
        }

        

        // ---------------------------------------------------------
        case MissionAction::ACT_BUZZER:
        {
            if (firstTick) {
                uint8_t v = (uint8_t)step.param;
                muppet_can_send(mcp, CAN_BUZZER_COMMAND, &v, 1);
            } else completeMissionStep(now, StepEndReason::COMPLETED);
            break;
        }

        // ---------------------------------------------------------
        case MissionAction::ACT_END:
            if (!firstTick) missionAbort(ABORT_END_OF_MISSION);
            break;
        default:
            missionAbort(ABORT_UNKNOWN);
            break;
    }
}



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


static void sendMissionSummary(MissionAbortReason reason) {
    uint8_t b[2];
    b[0] = static_cast<uint8_t>(reason);
    b[1] = g_mission.index;   // last step index

    muppet_can_send(mcp, CAN_MISSION_SUMMARY, b, sizeof(b));
}


//MissionAbort Helper

static void sendMissionFault(MissionAbortReason reason) {
    uint8_t payload[1];
    payload[0] = static_cast<uint8_t>(reason);

    muppet_can_send(mcp, CAN_MISSION_FAULT, payload, 1);

    if (DBG_MISC) {
        Serial.print(F("[MISSION] fault CAN sent: reason="));
        Serial.println(abortReasonToStr(reason));
    }
}

// Mission abort + logging
static void missionAbort(MissionAbortReason reason)
{
#if MCEN_WAVESHARE_CAN
    testRangePause.reset(); rangePauseReportPending=false; rangeHoldReported=false; speedRecoveryStagePending=0;
    if (reason != ABORT_END_OF_MISSION || !Stand::holding) driveStop();
#else
    driveStop();
#endif
    missionSetIntent(0, 0);
    sentinelActive = mission_allows_sentinel = false;
    g_wall_follow_active = false;
    const bool success = reason == ABORT_END_OF_MISSION;
    if (g_stepRT.started && !g_stepRT.completed) {
        StepEndReason end = success ? StepEndReason::COMPLETED :
            reason == ABORT_COLLISION ? StepEndReason::COLLISION :
            reason == ABORT_STALL ? StepEndReason::STALL :
            reason == ABORT_TIMEOUT ? StepEndReason::TIMEOUT :
            reason == ABORT_SUPERVISOR ? StepEndReason::USER_ABORT : StepEndReason::FAULT;
        sendMissionStepEnd(g_mission.index, end);
    }
    sendMissionSummary(reason);
    const uint8_t id = (uint8_t)currentMission;
    g_stepRT = {};
    g_mission = {};
    g_stall_start_ms = 0;
    g_stall_latched = g_stall_reported = g_odrive_stalled = false;
    enc_wd_armed_after_motion = false;
    currentMission = g_selectedMission = MISSION_NONE;
    currentMissionName = missionNames[MISSION_NONE];
    if (!robotIsFaulted()) robotSetMode(RobotMode::STBY);
    if (success) muppet_can_send(mcp, CAN_MISSION_COMPLETE, &id, 1);
    else sendMissionFault(reason);
}

// Legacy fallback
static void missionAbort() {
    missionAbort(ABORT_UNKNOWN);
}


// -----------------------------------------------------------
// Update IR validity based on timeout
// -----------------------------------------------------------
static void updateIrTimeout()
{
    uint32_t now = millis();

    if (now - ir_left_last_ms > IR_TIMEOUT_MS)
        ir_left_valid = false;

    if (now - ir_right_last_ms > IR_TIMEOUT_MS)
        ir_right_valid = false;
}

// -----------------------------------------------------------------------------
// Encoder Debuggers
// -----------------------------------------------------------------------------
static void debugDistanceMeters() {
  static uint32_t lastPrint = 0;
  uint32_t now = millis();

  if (!DBG_DISTANCE) return;
  if (now - lastPrint < 500) return;
  lastPrint = now;

  const float metersPerRev = ROBOT.mm_per_turn * 0.001f;

  float distL = encoderPos_L * metersPerRev;
  float distR = encoderPos_R * metersPerRev;
  float distAvg = 0.5f * (distL + distR);

  Serial.print(F("[DIST] L="));
  Serial.print(distL, 3);
  Serial.print(F(" m  R="));
  Serial.print(distR, 3);
  Serial.print(F(" m  AVG="));
  Serial.print(distAvg, 3);
  Serial.println(F(" m"));
}

static void debugEncoders() {
  static uint32_t lastPrint = 0;
  uint32_t now = millis();

  if (!DBG_ENCODERS) return;
  if (now - lastPrint < 500) return;

  lastPrint = now;

  Serial.print(F("[ENC] Lpos="));
  Serial.print(encoderPos_L, 3);
  Serial.print(F(" rev  Lvel="));
  Serial.print(encoderVel_L, 3);
  Serial.print(F(" r/s   |  Rpos="));
  Serial.print(encoderPos_R, 3);
  Serial.print(F(" rev  Rvel="));
  Serial.print(encoderVel_R, 3);
  Serial.println(F(" r/s"));
}


// -----------------------------------------------------------------------------
// Stepper Odometry
// -----------------------------------------------------------------------------


#if ROBOT_USE_STEPPER

static void updateStepperOdometry()
{
    // Raw step counts from Tic controllers
    int32_t port_steps = stepperDrive.getOdoPort();
    int32_t star_steps = stepperDrive.getOdoStarboard();

    // Match Node1 encoder convention:
    // Left  = port
    // Right = starboard
    static constexpr float STEPS_PER_REV = 3200.0f; // adjust to your hardware

    encoderPos_L = port_steps / STEPS_PER_REV;
    //encoderPos_R = -star_steps / STEPS_PER_REV;  // <-- FIX
    encoderPos_R = star_steps / STEPS_PER_REV;
}

#endif

// -----------------------------------------------------------------------------
// Stepper Odometry Debug (raw ticks)
// -----------------------------------------------------------------------------
#if ROBOT_USE_STEPPER

static void debugStepperOdometry1Hz()
{
    static uint32_t lastPrintMs = 0;
    uint32_t now = millis();

    if (now - lastPrintMs < 1000)
        return;

    lastPrintMs = now;

    Serial.print("[STEPPER ODO] port="); 
    Serial.print(encoderPos_L, 3);
    Serial.print(" star= ");
    Serial.println(encoderPos_R, 3);
}

static void debugOdomMeters1Hz()
{
    static uint32_t lastMs = 0;
    uint32_t now = millis();
    if (now - lastMs < 1000) return;
    lastMs = now;

    Serial.printf(
        "[ODOM] L=%.2f m  R=%.2f m  AVG=%.2f m\n",
        odom_Ldist_m,
        odom_Rdist_m,
        odom_avg_dist_m
    );
}

#endif

// -----------------------------------------------------------------------------
// odomUpdate40Hz
// -----------------------------------------------------------------------------
void odomUpdate40Hz()
{
    uint32_t now = millis();
    if (ROBOT.wheelbase_m <= 0 || ROBOT.mm_per_turn <= 0) return;
    if (now - lastOdomUpdateMs < 25)
        return;
    lastOdomUpdateMs = now;

    // The motion gate checks both axes before commands, including the first one.
    {
        uint32_t now_ms = millis();

        if (DBG_ENCODERS)
        {
            static uint32_t lastPrint = 0;
            if (now_ms - lastPrint > 500)
            {
                lastPrint = now_ms;
                float enc1_hz = (enc1_period_ms > 0) ? (1000.0f / enc1_period_ms) : 0.0f;
                float enc2_hz = (enc2_period_ms > 0) ? (1000.0f / enc2_period_ms) : 0.0f;
                Serial.print(F("[ENC RATE] A1: "));
                Serial.print(enc1_period_ms);
                Serial.print(F(" ms ("));
                Serial.print(enc1_hz, 1);
                Serial.print(F(" Hz)  |  A2: "));
                Serial.print(enc2_period_ms);
                Serial.print(F(" ms ("));
                Serial.print(enc2_hz, 1);
                Serial.println(F(" Hz)"));
            }
        }
    }

    // ----------------------------------------------------------
    // Odometry math
    // ----------------------------------------------------------
    const float rev_to_m = (ROBOT.mm_per_turn / 1000.0f);

    odom_Ldist_m     = encoderPos_L * rev_to_m;
    odom_Rdist_m     = encoderPos_R * rev_to_m;
    odom_avg_dist_m  = 0.5f * (odom_Ldist_m + odom_Rdist_m);

    odom_Lvel_mps    = encoderVel_L * rev_to_m;
    odom_Rvel_mps    = encoderVel_R * rev_to_m;
    odom_fwd_vel_mps = 0.5f * (odom_Lvel_mps + odom_Rvel_mps);

    float rot_rad_s = (odom_Rvel_mps - odom_Lvel_mps) / ROBOT.wheelbase_m;
    odom_rot_vel_dps = rot_rad_s * 57.2957795f;

    odom_heading_from_enc += odom_rot_vel_dps * 0.025f;
    if (odom_heading_from_enc >= 360.0f) odom_heading_from_enc -= 360.0f;
    if (odom_heading_from_enc <    0.0f) odom_heading_from_enc += 360.0f;

    // ----------------------------------------------------------
    // Stall detection — AUTO MODE ONLY
    // ----------------------------------------------------------
    if (!robotModeIs(RobotMode::AUTO))
    {
        g_stall_start_ms = 0;
        g_odrive_stalled = false;
        g_stall_reported = false;
        g_stall_active   = false;
    }
    else
    {
        bool commanded =
            (fabsf(g_cmd_vL) > STALL_CMD_THRESHOLD) ||
            (fabsf(g_cmd_vR) > STALL_CMD_THRESHOLD);

        bool moving =
            (fabsf(odom_Lvel_mps) > STALL_VEL_THRESHOLD_MPS) ||
            (fabsf(odom_Rvel_mps) > STALL_VEL_THRESHOLD_MPS);

        if (commanded && !moving)
        {
            if (g_stall_start_ms == 0)
                g_stall_start_ms = now;

            if (!g_odrive_stalled &&
                (now - g_stall_start_ms) >= STALL_DETECT_MS)
            {
                g_odrive_stalled = true;
                g_stall_active   = true;

                Serial.println(F("[STALL] Motor stall detected"));

                if (!g_stall_reported)
                {
                    uint8_t b = 1;
                    muppet_can_send(mcp, CAN_STALL_EVENT, &b, 1);
                    g_stall_reported = true;
                }
            }
        }
        else
        {
            g_stall_start_ms = 0;
            g_odrive_stalled = false;
            g_stall_reported = false;
            g_stall_active   = false;
        }
    }

    // ----------------------------------------------------------
    // Fast polling hint (AUTO mission context)
    // ----------------------------------------------------------
    bool fastPoll = false;

    if (g_mission.active)
    {
        const MissionStep &step = g_mission.steps[g_mission.index];

        if (step.action == MissionAction::ACT_TURN_TO_HEADING ||
            step.action == MissionAction::ACT_TURN_RELATIVE)
        {
            fastPoll = true;
        }
        else if (step.action == MissionAction::ACT_DRIVE_DIST)
        {
            float curRev = 0.5f * (encoderPos_L + encoderPos_R);
            float remRev = mission_target_rev - curRev;
            float rem_m  = fabsf(remRev * rev_to_m);

            if (rem_m < 0.50f)
                fastPoll = true;
        }
    }

    // ----------------------------------------------------------
    // Pose integration (only when commanded)
    // ----------------------------------------------------------
    {
        bool commandedMotion =
            (fabsf(g_cmd_vL) > 0.01f) || (fabsf(g_cmd_vR) > 0.01f);

        if (commandedMotion)
        {
            float currentDist = odom_avg_dist_m;
            float delta_d = currentDist - pose_prev_odom_dist_m;

            pose_theta_deg = imu_heading_deg;
            float theta_rad = pose_theta_deg * 0.01745329251f;

            pose_x_m += delta_d * cosf(theta_rad);
            pose_y_m += delta_d * sinf(theta_rad);

            pose_prev_odom_dist_m = currentDist;
        }
    }

    odriveSetFastPolling(fastPoll);
}


// ============================================================================
//  Semantic Monitoring
// ============================================================================

static IntentDeltaState g_intentDelta = { false, false, 0 };

static void intentDeltaMonitor(uint32_t now)
{
    if (!robotModeIs(RobotMode::AUTO)) return;
    if (!g_mission.active) return;

    const MissionStep &step = g_mission.steps[g_mission.index];

    // Only monitor motion steps
    if (step.action != MissionAction::ACT_DRIVE_DIST &&
        step.action != MissionAction::ACT_TURN_TO_HEADING &&
        step.action != MissionAction::ACT_TURN_RELATIVE)
        return;

    float intent_fwd = fabsf(g_intent_fwd);
    float actual_fwd = fabsf(odom_fwd_vel_mps);

    bool blocked =
        (intent_fwd > INTENT_FWD_MIN) &&
        (actual_fwd < ACTUAL_FWD_EPS_MPS);

    bool dragging =
        (intent_fwd > INTENT_FWD_MIN) &&
        (actual_fwd < intent_fwd * DRAG_RATIO);

    if ((blocked || dragging) && !g_intentDelta.active)
    {
        g_intentDelta.active   = true;
        g_intentDelta.start_ms = now;
        g_intentDelta.reported = false;
    }

    if (g_intentDelta.active && !g_intentDelta.reported)
    {
        if ((now - g_intentDelta.start_ms) >= INTENT_HOLD_MS)
        {
            IntentDeltaEvent ev =
                blocked ? IntentDeltaEvent::INTENT_BLOCKED
                        : IntentDeltaEvent::INTENT_DRAGGING;

            sendIntentDeltaEvent(ev, step.action, g_mission.index,
                                 now - g_intentDelta.start_ms);

            g_intentDelta.reported = true;
        }
    }

    if (!blocked && !dragging)
    {
        g_intentDelta.active = false;
    }
}



static inline void sendSentinelEvent(SentinelEvent ev)
{
    uint8_t b = static_cast<uint8_t>(ev);
    muppet_can_send(mcp, CAN_SENTINEL_EVENT, &b, 1);
}



static void sendSentinelReasonOnce(
    SentinelReason reason,
    uint8_t phase,
    uint8_t context
)
{
    uint8_t b[4];
    b[0] = static_cast<uint8_t>(reason);
    b[1] = static_cast<uint8_t>(phase);
    b[2] = context;
    b[3] = 0;

    muppet_can_send(mcp, CAN_SENTINEL_REASON, b, sizeof(b));

#if DBG_MISC
    Serial.print(F("[SENTINEL] reason="));
    Serial.print((int)reason);
    Serial.print(F(" phase="));
    Serial.println((int)phase);
#endif
}

// ============================================================================
// Bubble Map Update
//
// Responsibilities:
//   - Build a SHORT-LIVED local occupancy map (ephemeral per tick)
//   - Consume ONLY sensor state already captured by onCanFrame()
//   - Interpret sensor meaning (range, out-of-range, free vs occupied)
//
// ARCHITECTURE RULES:
//   * bubbleMapUpdate() MUST NOT read CAN directly
//   * *_valid means "fresh data", NOT "obstacle present"
//   * Out-of-range distances imply FREE space
//   * Stale sensors contribute NOTHING (unknown)
// ============================================================================
void bubbleMapUpdate()
{
    // ----------------------------------------------------------
    // 1) Reset map every tick
    //    (bubble map is ephemeral and rebuilt continuously)
    // ----------------------------------------------------------
    bm_clear();

    // ==========================================================
    // FRONT ToF (angle = 0°)
    // ==========================================================
    if (tof_front_valid)
    {
        // Convert mm → meters
        float d_m = tof_front_mm * 0.001f;

        // Clamp ray length to bubble radius
        float ray_m = min(d_m, BM_RADIUS_M);

        // ------------------------------------------------------
        // Mark FREE space along the ray
        // ------------------------------------------------------
        for (float r = 0.0f; r < ray_m; r += BM_RES_M)
        {
            int cx = BM_CENTER;
            int cy = BM_CENTER + (int)roundf(r / BM_RES_M);
            bm_setCell(cx, cy, BM_FREE);
        }

        // ------------------------------------------------------
        // Mark obstacle ONLY if within bubble radius
        // Out-of-range ⇒ NO obstacle ⇒ free corridor
        // ------------------------------------------------------
        if (d_m > 0.0f && d_m <= BM_RADIUS_M)
        {
            int cx = BM_CENTER;
            int cy = BM_CENTER + (int)roundf(d_m / BM_RES_M);
            bm_setCell(cx, cy, BM_OCCUPIED);
        }
    }

    // ==========================================================
    // LEFT IR (angle = +90°)
    // ==========================================================
    if (ir_left_valid)
    {
        float d_m = ir_left_mm * 0.001f;
        float ray_m = min(d_m, BM_RADIUS_M);

        // ------------------------------------------------------
        // Ray trace left
        // ------------------------------------------------------
        for (float r = 0.0f; r < ray_m; r += BM_RES_M)
        {
            int cx = BM_CENTER - (int)roundf(r / BM_RES_M);
            int cy = BM_CENTER;
            bm_setCell(cx, cy, BM_FREE);
        }

        // ------------------------------------------------------
        // Obstacle mark (only if inside bubble)
        // ------------------------------------------------------
        if (d_m > 0.0f && d_m <= BM_RADIUS_M)
        {
            int cx = BM_CENTER - (int)roundf(d_m / BM_RES_M);
            int cy = BM_CENTER;
            bm_setCell(cx, cy, BM_OCCUPIED);
        }
    }

    // ==========================================================
    // RIGHT IR (angle = -90°)
    // ==========================================================
    if (ir_right_valid)
    {
        float d_m = ir_right_mm * 0.001f;
        float ray_m = min(d_m, BM_RADIUS_M);

        // ------------------------------------------------------
        // Ray trace right
        // ------------------------------------------------------
        for (float r = 0.0f; r < ray_m; r += BM_RES_M)
        {
            int cx = BM_CENTER + (int)roundf(r / BM_RES_M);
            int cy = BM_CENTER;
            bm_setCell(cx, cy, BM_FREE);
        }

        // ------------------------------------------------------
        // Obstacle mark
        // ------------------------------------------------------
        if (d_m > 0.0f && d_m <= BM_RADIUS_M)
        {
            int cx = BM_CENTER + (int)roundf(d_m / BM_RES_M);
            int cy = BM_CENTER;
            bm_setCell(cx, cy, BM_OCCUPIED);
        }
    }

    // ----------------------------------------------------------
    // NOTE:
    //  - Cells never written this tick remain BM_UNKNOWN
    //  - Unknown ≠ blocked (VFH should treat cautiously)
    //  - This function does NOT steer or slow the robot
    // ----------------------------------------------------------
}



// -----------------------------------------------------------------------------
// Bumper
// -----------------------------------------------------------------------------
static void bumper_poll() {
  uint32_t now = millis();
#if MCEN_WAVESHARE_CAN
  // Assert immediately, debounce only release. Either contact inhibits motion.
  const bool state = !digitalRead(PIN_BUMPER_LEFT) || !digitalRead(PIN_BUMPER_RIGHT);
  if (state) lastBumperEvent = now;
  if (state == bumperTriggered || (!state && now - lastBumperEvent < BUMPER_DEBOUNCE_MS)) return;
  bumperTriggered = state;
  Serial.println(state ? F("[GONZO] bumper pressed") : F("[GONZO] bumper released"));
  const uint8_t event = state;
  muppet_can_send(mcp, CAN_BUMPER_EVENT, &event, 1);
#else
  bool state = digitalRead(PIN_BUMPER_IN);
  state = !state; // active-low

  if (state != bumperPrevState && (now - lastBumperEvent) > BUMPER_DEBOUNCE_MS) {
    lastBumperEvent = now;
    bumperPrevState = state;
    bumperTriggered = state;

    uint8_t b[1] = { (uint8_t)(state ? 1 : 0) };

    muppet_can_send(mcp, CAN_BUMPER_EVENT, b, 1);
    ledFlashTx();

    if (DBG_MISC) {
      Serial.print(F("[BUMPER] "));
      Serial.println(state ? F("PRESSED") : F("RELEASED"));
    }
  }
#endif
}

// -----------------------------------------------------------------------------
// Mission table resolver
// -----------------------------------------------------------------------------
static const MissionStep* resolveMissionTable(MissionID m, size_t &count)
{
    switch (m)
    {
        case MISSION_SBC1:
            count = sizeof(mission_SBC1) / sizeof(mission_SBC1[0]);
            return mission_SBC1;

        case MISSION_SBC2:
            count = sizeof(mission_SBC2) / sizeof(mission_SBC2[0]);
            return mission_SBC2;

        case MISSION_SBC3:
            count = sizeof(mission_SBC3) / sizeof(mission_SBC3[0]);
            return mission_SBC3;

        case MISSION_MAGELLAN:
            if (!ROBOT_HAS_NAV_GPS) {
                // Robot has no nav GPS; treat this as unavailable.
                count = 0;
                return nullptr;
            }
            count = sizeof(mission_MAGELLAN) / sizeof(mission_MAGELLAN[0]);
            return mission_MAGELLAN;
        case MISSION_PCC:
            count = sizeof(mission_PCC) / sizeof(mission_PCC[0]);
            return mission_PCC;

        case MISSION_TEST:
            count = sizeof(mission_TEST) / sizeof(mission_TEST[0]);
            return mission_TEST;


        case MISSION_NONE:
        default:
            count = 0;
            return nullptr;
    }
}

// -----------------------------------------------------------------------------
// Safety helpers
// -----------------------------------------------------------------------------
static void applySafetyMotorStop() {
  driveStop();
  if (DBG_MISC) Serial.println(F("[SAFETY] Motor stop"));
}

static void clearTiltFault() {
  tiltFaultLatch    = false;
  safetyState       = SAFE_NORMAL;
  g_systemFaultBits &= ~FAULT_BIT_TILT;
  if (DBG_MISC) Serial.println(F("[SAFETY] Tilt fault cleared"));
}

static void updateSafety()
{
    const uint32_t unow = millis();

    // ----------------------------------------------------------
    // BOOT / STANDBY SAFETY SUPPRESSION (Node-1 real primitives)
    // ----------------------------------------------------------
    if (robotModeIs(RobotMode::STBY) || robotModeIs(RobotMode::RC_SELECTED) || robotIsFaulted()
#if MCEN_WAVESHARE_CAN
        || robotModeIs(RobotMode::BOOT) // dedicated startup hazard checks in Stand::serviceStartup
#endif
        )
    {
        // Do not assert motion feedback gates while idle or already faulted
        if (!tiltFaultLatch)
            safetyState = SAFE_NORMAL;

        return;
    }

    // ----------------------------------------------------------
    // IMU freshness gate
    // ----------------------------------------------------------
    if (!imu_fresh || unow - imu_last_ms > IMU_TIMEOUT_MS) {
        captureGate(12,ABORT_SENSOR_LOSS,unow,uint8_t(MotionAuthority::NONE),255);
        driveStop();
        robotSetMode(RobotMode::FAULT);
        if (g_mission.active) missionAbort(ABORT_SENSOR_LOSS);
        return;
    }
#if ROBOT_USE_ODRIVE
    if (!testEncoderReady(unow)) {
        captureGate(13,ABORT_ENCODER_FEEDBACK_LOSS,unow,uint8_t(MotionAuthority::NONE),255);
        driveStop();
        robotSetMode(RobotMode::FAULT);
        const uint32_t limit=(g_mission.active && currentMission==MISSION_TEST)?201:ENC_WD_TIMEOUT_MS;
        uint8_t mask = (!enc1_valid || unow - enc1_last_ms >= limit ||
                        !isfinite(encoderPos_L) || !isfinite(encoderVel_L)) ? 1 : 0;
        if (!enc2_valid || unow - enc2_last_ms >= limit ||
            !isfinite(encoderPos_R) || !isfinite(encoderVel_R)) mask |= 2;
        muppet_can_send(mcp, CAN_ENCODER_FAULT, &mask, 1);
        if (g_mission.active) missionAbort(ABORT_ENCODER_FEEDBACK_LOSS);
        return;
    }
#endif

    // ----------------------------------------------------------
    // Compute absolute tilt magnitudes (IMU IS FRESH HERE)
    // ----------------------------------------------------------
    float magRoll  = fabsf(imu_roll_deg);
    float magPitch = fabsf(imu_pitch_deg);
    float tiltMag  = max(magRoll, magPitch);

    SafetyState prev = safetyState;

    // ----------------------------------------------------------
    // Safety state machine (UNCHANGED BEHAVIOR)
    // ----------------------------------------------------------
    if (tiltFaultLatch)
    {
        safetyState = SAFE_TILT_FAULT;
    }
    else if (tiltMag >= TILT_FAULT_DEG)
    {
        safetyState    = SAFE_TILT_FAULT;
        tiltFaultLatch = true;
        g_systemFaultBits |= FAULT_BIT_TILT;

        applySafetyMotorStop();
        robotSetMode(RobotMode::FAULT);
    }
    else if (tiltMag >= TILT_WARN_DEG)
    {
        safetyState = SAFE_WARNING;
    }
    else
    {
        safetyState = SAFE_NORMAL;
    }

    // ----------------------------------------------------------
    // Normalize tilt severity (0–100%)
    // ----------------------------------------------------------
    auto normalizeTiltPct = [&](float magDeg) -> uint8_t
    {
        float pct = 0.0f;

        if (magDeg <= TILT_WARN_DEG)
            pct = (magDeg / TILT_WARN_DEG) * 50.0f;
        else if (magDeg <= TILT_FAULT_DEG)
            pct = 50.0f +
                  ((magDeg - TILT_WARN_DEG) /
                   (TILT_FAULT_DEG - TILT_WARN_DEG)) * 50.0f;
        else
            pct = 100.0f;

        return (uint8_t)constrain(pct, 0.0f, 100.0f);
    };

    const uint8_t roll_pct  = normalizeTiltPct(magRoll);
    const uint8_t pitch_pct = normalizeTiltPct(magPitch);

    // ----------------------------------------------------------
    // Build CAN_TILT_HAZARD_EVENT payload
    // ----------------------------------------------------------
    int16_t r10 = (int16_t)(imu_roll_deg  * 10.0f);
    int16_t p10 = (int16_t)(imu_pitch_deg * 10.0f);

    uint8_t tilt_msg[8] = {0};

    tilt_msg[0] = (uint8_t)(r10 & 0xFF);
    tilt_msg[1] = (uint8_t)((r10 >> 8) & 0xFF);
    tilt_msg[2] = (uint8_t)(p10 & 0xFF);
    tilt_msg[3] = (uint8_t)((p10 >> 8) & 0xFF);
    tilt_msg[4] = roll_pct;
    tilt_msg[5] = pitch_pct;
    tilt_msg[6] = (uint8_t)safetyState;
    tilt_msg[7] = 0;

    // ----------------------------------------------------------
    // Publish rules
    // ----------------------------------------------------------
    static uint32_t lastTiltTxMs = 0;
    const uint32_t now = millis();

    bool stateChanged = (prev != safetyState);
    bool periodicDue  = (now - lastTiltTxMs) >= 1000;

    if (stateChanged || periodicDue)
    {
        muppet_can_send(mcp, CAN_TILT_HAZARD_EVENT, tilt_msg, sizeof(tilt_msg));
        lastTiltTxMs = now;
        if (DBG_IMU)
        {
            Serial.print("[IMU] Normalized Tilt Sent at ");
            Serial.println(CAN_TILT_HAZARD_EVENT);
        }
        ledFlashTx();
    }

    // ----------------------------------------------------------
    // Existing system fault broadcast (UNCHANGED)
    // ----------------------------------------------------------
    if (stateChanged && safetyState == SAFE_TILT_FAULT)
    {
        muppet_can_send(mcp, CAN_SYSTEM_FAULTS, &g_systemFaultBits, 1);
    }
}

// ======================================================================
// Can sender for semantic data
// ======================================================================


static void sendIntentDeltaEvent(IntentDeltaEvent ev,
                                 MissionAction action,
                                 uint8_t stepIdx,
                                 uint32_t duration_ms)
{
    uint8_t b[6];
    b[0] = static_cast<uint8_t>(ev);
    b[1] = static_cast<uint8_t>(action);
    b[2] = stepIdx;

    memcpy(&b[3], &duration_ms, 3); // low 24 bits is plenty

    muppet_can_send(mcp, CAN_INTENT_DELTA_EVENT, b, sizeof(b));

    if (DBG_MISC) {
        Serial.print(F("[INTENT] delta ev="));
        Serial.print((int)ev);
        Serial.print(F(" step="));
        Serial.print(stepIdx);
        Serial.print(F(" dur="));
        Serial.println(duration_ms);
    }
}

// ======================================================================
// 1 Hz Publishers: Total Distance Travelled + Mission Target Heading
// ======================================================================
static void publish_1Hz_diagnostics()
{
    uint32_t now = millis();

    if (now - lastDistTotalTx >= 1000)
    {
        lastDistTotalTx = now;

        float dist = odom_avg_dist_m;
        uint8_t b[4];
        memcpy(b, &dist, 4);

        muppet_can_send(mcp, CAN_DIST_TOTAL, b, 4);

        if (DBG_CAN_TX) {
            Serial.print(F("[CAN TX] DIST_TOTAL="));
            Serial.println(dist, 3);
        }
        ledFlashTx();
    }

    if (now - lastTargetHeadingTx >= 1000)
    {
        lastTargetHeadingTx = now;

        float h = 0.0f;

        if (robotModeIs(RobotMode::AUTO) && g_mission.active) {
            h = mission_target_heading;
        }

        uint8_t b[4];
        memcpy(b, &h, 4);

        muppet_can_send(mcp, CAN_TARGET_HEADING, b, 4);

        if (DBG_CAN_TX) {
            Serial.print(F("[CAN TX] TARGET_HEADING="));
            Serial.println(h, 2);
        }
        ledFlashTx();
    }
}


// ======================================================
// 2 Hz Pose Publisher
// ======================================================
// ======================================================
// 2 Hz Pose Publisher
// ======================================================
static void publish_2Hz_pose()
{
    uint32_t now = millis();
    if (now - lastPoseTxMs >= 500)   // 2 Hz
    {
        lastPoseTxMs = now;

        // XY
        uint8_t bxy[8];
        memcpy(&bxy[0], &pose_x_m, 4);
        memcpy(&bxy[4], &pose_y_m, 4);
        muppet_can_send(mcp, CAN_POSE_XY, bxy, 8);

        // Heading
        float h = pose_theta_deg;
        uint8_t bh[4];
        memcpy(bh, &h, 4);
        muppet_can_send(mcp, CAN_POSE_THETA, bh, 4);
    }
}



    
// -----------------------------------------------------------------------------
// RC arming handler (button-based)
// -----------------------------------------------------------------------------
static void disarmRC()
{
    g_rcArmState = RcArmState::DISCONNECTED;
    neutralReleased = axesReceived = rcAxesNeutral = rcDiagNeutral = rcArmEdge = false;
    gp = {};
    rcResetIntent();
    if (rcModeSelected()) {
        if (robotModeIs(RobotMode::RC)) driveStop();
        robotSetMode(RobotMode::STBY);
    }
}

// One request per input attachment. Decide on reception; never queue a takeover.
// Missing motor feedback does not prevent a DISARMED reservation.
static void rcRequestSelection(uint32_t now)
{
    if (!ENABLE_RC || !robotModeIs(RobotMode::STBY) ||
        g_selectedMission != MISSION_NONE || g_mission.active ||
        tiltFaultLatch || bumperTriggered || !rcInputsFresh(now) || gp.btnA) return;
#if MCEN_WAVESHARE_CAN
    if (Stand::requested || Stand::running) return;
#endif
    neutralReleased = rcArmEdge = false;
    rcResetIntent();
    g_rcArmState = RcArmState::CONNECTED_UNARMED;
    robotSetMode(RobotMode::RC_SELECTED);
}

static void rcHandleArming()
{
    const uint32_t now = millis();
    if (!ENABLE_RC) return;
    // Retain a fresh candidate axes packet in STBY for the following diagnostic
    // packet. Outside RC modes, never retain arming permission.
    if (!rcModeSelected()) {
        if (!robotModeIs(RobotMode::STBY) || g_rcArmState != RcArmState::DISCONNECTED ||
            (axesReceived && now - g_last_rc_ms > RC_FRESH_MS)) disarmRC();
        return;
    }
    if (!rcInputsFresh(now) || gp.btnB || robotIsFaulted()) {
        disarmRC();
        return;
    }
    if (robotModeIs(RobotMode::RC)) {
        if (!rcFresh(now) || !motionReady(now)) disarmRC();
        return;
    }
    // Selected is not armed. Only a fresh A rising edge after neutral/release
    // AND readiness can enter RC. Held A cannot arm when feedback later returns.
    const bool edge = rcArmEdge;
    rcArmEdge = false;
    if (!motionReady(now)) {
        neutralReleased = false;
        return;
    }
    if (!gp.btnA) {
        neutralReleased = rcAxesNeutral && rcDiagNeutral;
        return;
    }
    const bool canArm = edge && neutralReleased && rcAxesNeutral && rcDiagNeutral;
    neutralReleased = false;
    if (!canArm) return;
#if MCEN_WAVESHARE_CAN
    if (!Stand::begin(now)) { disarmRC(); return; }
#endif
    rcResetIntent();
    g_rcArmState = RcArmState::ARMED;
    robotSetMode(RobotMode::RC);
}
// -----------------------------------------------------------------------------
static void rcResetIntent()
{
    cmdL = 0.0f;
    cmdR = 0.0f;

    g_intent_rc.vL    = 0.0f;
    g_intent_rc.vR    = 0.0f;
    g_intent_rc.ts_ms = millis();
}

static void rcResetAccelState()
{
    // Currently nothing beyond cmdL/cmdR,
    // but keeping this explicit allows future expansion
    cmdL = 0.0f;
    cmdR = 0.0f;
}


// -----------------------------------------------------------------------------
// RC mixer: Gamepad → *Motion Intent* (NO direct motor control)
//  - Produces g_intent_rc (vL/vR) with accel limiting + shaping
//  - Does NOT gate on RobotMode::RC (authority arbitration decides)
//  - Does NOT call driveStop()/driveSetVelocity() (Step A refactor)
// -----------------------------------------------------------------------------
static void rc_drive_update()
{
    static uint32_t lastUpdateMs = 0;

    const uint32_t now  = millis();
    const uint32_t prev = lastUpdateMs;
    lastUpdateMs = now;

    // HARD GATE: RC must be ARMED

    if (g_rcArmState != RcArmState::ARMED)
    {
        g_intent_rc.vL    = 0.0f;
        g_intent_rc.vR    = 0.0f;
        g_intent_rc.ts_ms = now;

        if (DBG_RC && (now % 1000 < 20)) {
            Serial.println(F("[RC] connected but UNARMED"));
        }
        return;
    }


#if MCEN_WAVESHARE_CAN
    if (!Stand::running) { rcResetIntent(); return; }
#endif
    float dt = (now - prev) * 0.001f;
    if (dt <= 0.0f) dt = 0.001f;

    float fwd  = 0.0f;
    float turn = 0.0f;

    // ----------------------------------------------------------
    // Hard safety conditions → zero RC intent (authority may still stop motors)
    // ----------------------------------------------------------
    if (robotModeIs(RobotMode::ESTOP) ||
        safetyState == SAFE_TILT_FAULT ||
        bumperTriggered ||
        robotIsFaulted())
    {
        cmdL = 0.0f;
        cmdR = 0.0f;

        g_intent_rc.vL    = 0.0f;
        g_intent_rc.vR    = 0.0f;
        g_intent_rc.ts_ms = now;

        return;
    }

    // ----------------------------------------------------------
    // No gamepad → do nothing
    // Authority layer handles takeover / motor stop
    // ----------------------------------------------------------
    if (!gp.connected)
    {
        return;
    }
    // ----------------------------------------------------------
    // Raw joystick input
    // ----------------------------------------------------------
    const float rawFwd  = (gp.y / 128.0f);
    const float rawTurn =  (gp.x / 128.0f);

    // ----------------------------------------------------------
    // Expo shaping
    // ----------------------------------------------------------
    const float EXPO = 0.40f;
    auto expoFn = [&](float v) -> float {
        return (EXPO * v * v * v) + ((1.0f - EXPO) * v);
    };

    fwd  = expoFn(rawFwd);
    turn = expoFn(rawTurn);

    // ----------------------------------------------------------
    // Deadband
    // ----------------------------------------------------------
    const float DEADBAND = 0.04f;
    if (fabsf(fwd)  < DEADBAND) fwd  = 0.0f;
    if (fabsf(turn) < DEADBAND) turn = 0.0f;

    // ----------------------------------------------------------
    // Reduce turn authority as forward increases
    // ----------------------------------------------------------
    const float maxTurn = 1.0f - fabsf(fwd);
    turn *= maxTurn;

    // ----------------------------------------------------------
    // Target wheel velocities (rev/s)
    const float scale = MCEN_WAVESHARE_CAN ? ROBOT.max_speed_rev : 3.0f;
    // ----------------------------------------------------------
    const float targetL = constrain((fwd + turn) * scale, -scale, scale);
    const float targetR = constrain((fwd - turn) * scale, -scale, scale);

    // ----------------------------------------------------------
    // Acceleration limiting
    // ----------------------------------------------------------
    const float ACC   = RC_ACCEL_RATE;
    const float DECEL = RC_DECEL_RATE;

    const float maxUp   = ACC   * dt;
    const float maxDown = DECEL * dt;

    auto stepToward = [&](float current, float target) -> float {
        float delta = target - current;
        if (delta > 0.0f) {
            if (delta > maxUp) delta = maxUp;
        } else {
            if (delta < -maxDown) delta = -maxDown;
        }
        return current + delta;
    };

    cmdL = stepToward(cmdL, targetL);
    cmdR = stepToward(cmdR, targetR);

    // ----------------------------------------------------------
    // Publish RC motion intent (semantic only)
    // ----------------------------------------------------------
    g_intent_rc.vL    = cmdL;
    g_intent_rc.vR    = -cmdR;
    g_intent_rc.ts_ms = now;

    // ----------------------------------------------------------
    // Debug output
    // ----------------------------------------------------------
    if (DBG_RC && (now % 200 < 10))
    {
        Serial.print(F("[RC] fwd="));   Serial.print(fwd, 2);
        Serial.print(F(" turn="));      Serial.print(turn, 2);
        Serial.print(F(" cmdL="));      Serial.print(cmdL, 2);
        Serial.print(F(" cmdR="));      Serial.println(cmdR, 2);
    }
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
// -----------------------------------------------------------------------------
// CAN RX Dispatcher
//
// Responsibilities:
//   - Route incoming CAN frames to owning subsystems
//   - Update sensor *state only* (value + timestamp + freshness)
//   - Update peer presence
//   - Handle RC presence (freshness) and RC motion separately
//
// ARCHITECTURE RULES (IMPORTANT):
//   * onCanFrame() MUST NOT interpret sensor meaning
//   * onCanFrame() MUST NOT update bubble maps or avoidance logic
//   * *_valid flags indicate FRESHNESS, NOT obstacle presence
//   * Range interpretation happens in bubbleMapUpdate()
// -----------------------------------------------------------------------------
static void onCanFrame(uint16_t id, const uint8_t *data, uint8_t len)
{
    const uint32_t now = millis();
    if (id == CAN_ESTOP_COMMAND) {
#if MCEN_WAVESHARE_CAN
        if (robotModeIs(RobotMode::BOOT)) {
            Stand::recordDriveDiag(GonzoBoot::Reason::Estop, now);
            g_systemFaultBits |= FAULT_BIT_DRIVE_STARTUP;
            Stand::startup.finish();
            faultBeforeStop = true;
        }
#endif
        faultBeforeStop |= robotModeIs(RobotMode::FAULT);
        robotSetMode(RobotMode::ESTOP);
#if MCEN_WAVESHARE_CAN
        Stand::stop(); // even if local software thinks both drives are idle
#endif
        driveStop();
        disarmRC();
        g_selectedMission = MISSION_NONE;
        if (g_mission.active) missionAbort(ABORT_ESTOP);
        return;
    }
    if (id == CAN_ESTOP_CLEAR) {
#if MCEN_WAVESHARE_CAN
        if (!Stand::startup.elapsed(now) || Stand::stopping || !Stand::healthy(now) ||
            !Stand::both(AXIS_STATE_IDLE)) return; // do not clear before confirmed stop
#endif
        if ((len == 0 || (len == 1 && data[0] == 1)) && robotModeIs(RobotMode::ESTOP)
            && !bumperTriggered && tiltReady(now)) {
            robotSetMode((tiltFaultLatch || faultBeforeStop) ? RobotMode::FAULT : RobotMode::STBY);
            faultBeforeStop = false;
        }
        return;
    }
    if (DBG_CAN)
        filteredCanPrint(id, data, len);

    // ----------------------------------------------------------
    // ODrive + housekeeping
    // ----------------------------------------------------------
#if MCEN_WAVESHARE_CAN
    Stand::heartbeat(id, data, len);
#endif
    odriveOnCanFrame(id, data, len, MCEN_WAVESHARE_CAN != 0);
    updateVbat();

    // ----------------------------------------------------------
    // Node 2 heartbeat only. Other traffic cannot renew this link.
    // ----------------------------------------------------------
    if (id == CAN_NODE2_HEARTBEAT && len == 1 && data[0] == 0x7F)
    {
        peer_last_ms = now;
    }

    // ----------------------------------------------------------
    // System reset (clear latched faults)
    // ----------------------------------------------------------
    if (id == CAN_SYSTEM_RESET && len == 1 && data[0] == 0x01)
    {
#if MCEN_WAVESHARE_CAN
        if (!Stand::startup.elapsed(now)) return;
#endif
        if (robotModeIs(RobotMode::FAULT) && !bumperTriggered && tiltReady(now) &&
            fabsf(imu_roll_deg) < TILT_WARN_DEG && fabsf(imu_pitch_deg) < TILT_WARN_DEG &&
            rangeReady(now)) {
#if MCEN_WAVESHARE_CAN
            if (Stand::unexpected.latched) {
                const bool idle = Stand::healthy(now) && Stand::both(AXIS_STATE_IDLE) &&
                                  !Stand::requested && !Stand::holding && !Stand::stopping;
                // Encoder polls are intentionally off in FAULT. Reset solely
                // to STBY once both drives confirm clean IDLE. A future start
                // still requires fresh encoder feedback and a new selection.
                if (!idle || !Stand::unexpected.clear(idle)) return;
                g_systemFaultBits &= ~(FAULT_BIT_UNAUTHORIZED_DRIVE | FAULT_BIT_DRIVE_SAFETY | GonzoPoll::txMask);
                Stand::driveDiag = {};
                Stand::bootCalibrationError = false;
                enc1_valid = enc2_valid = false;
                g_selectedMission = MISSION_NONE;
                clearTiltFault();
                robotSetMode(RobotMode::STBY);
                return;
            }
            if ((g_systemFaultBits & FAULT_BIT_DRIVE_STARTUP) &&
                !(g_systemFaultBits & ~(FAULT_BIT_DRIVE_STARTUP | FAULT_BIT_TILT))) {
                if (!Stand::healthy(now) || !Stand::both(AXIS_STATE_IDLE) ||
                    Stand::requested || Stand::holding || Stand::stopping) return;
                // During FAULT no encoder polling. Explicit reset only to
                // disarmed STBY, where fresh encoder gates apply before arming.
                g_systemFaultBits &= ~FAULT_BIT_DRIVE_STARTUP;
                Stand::startup.finish();
                Stand::driveDiag = {};
                Stand::bootCalibrationError = false;
                enc1_valid = enc2_valid = false;
                g_selectedMission = MISSION_NONE;
                clearTiltFault();
                robotSetMode(RobotMode::STBY);
                return;
            }
#endif
#if MCEN_WAVESHARE_CAN
            if (Stand::healthy(now) && Stand::both(AXIS_STATE_IDLE) &&
                !Stand::requested && !Stand::holding && !Stand::stopping) {
                enc1_valid=enc2_valid=false;
#else
            if (feedbackReady(now)) {
#endif
#if MCEN_WAVESHARE_CAN
                // Preserve the existing reset gate; do not clear on successful TX.
                g_systemFaultBits &= ~(GonzoPoll::txMask | FAULT_BIT_DRIVE_STARTUP | FAULT_BIT_UNAUTHORIZED_DRIVE | FAULT_BIT_DRIVE_SAFETY);
                Stand::driveDiag = {};
                Stand::bootCalibrationError = false;
#endif
                clearTiltFault();
                robotSetMode(RobotMode::STBY);
            }
        }
        return;
    }

    // ----------------------------------------------------------
    // IMU Heading (degrees, normalized 0–360)
    // ----------------------------------------------------------
    if (id == CAN_IMU_HEADING && len == 4)
    {
        const float heading = le_to_f32(data);
        if (!isfinite(heading) || fabsf(heading) > 360) { headingAt = 0; return; }
        imu_heading_deg = heading;
        headingAt = now;

        if (imu_heading_deg < 0.0f)
            imu_heading_deg += 360.0f;
        else if (imu_heading_deg >= 360.0f)
            imu_heading_deg -= 360.0f;

        if (DBG_IMU)
        {
            Serial.print(F("[IMU] Heading="));
            Serial.println(imu_heading_deg, 2);
        }
        return;
    }

    // ----------------------------------------------------------
    // Pose reset command (float x, float y)
    // ----------------------------------------------------------
    if (id == CAN_POSE_SET && len == 8)
    {
        memcpy(&pose_x_m, &data[0], 4);
        memcpy(&pose_y_m, &data[4], 4);

        pose_theta_deg = imu_heading_deg;

        if (DBG_MISC)
        {
            Serial.print(F("[POSE] Set x="));
            Serial.print(pose_x_m, 3);
            Serial.print(F(" y="));
            Serial.println(pose_y_m, 3);
        }

        uint8_t tone = 1;
        muppet_can_send(mcp, CAN_BUZZER_COMMAND, &tone, 1);
        return;
    }

    // ----------------------------------------------------------
    // Front ToF (Node2)
    // ----------------------------------------------------------
#if MCEN_WAVESHARE_CAN
    if (id == CAN_TOF_FRONT_SAMPLE && len == 8) {
        testRange.sample(now,data[0],uint16_t(data[1])|(uint16_t(data[2])<<8),data[3],data[4],
            uint16_t(data[5])|(uint16_t(data[6])<<8),data[7],
            !g_mission.active && !robotModeIs(RobotMode::RC));
        return;
    }
    if (id == CAN_TOF_FRONT_STATUS && len == 3) {
        testRange.status(now,data[0],data[1],data[2]);
        return;
    }
#endif
    if (id == CAN_TOF_FRONT && len == 2) {
        tof_front_mm      = data[0] | (data[1] << 8);
        tof_front_last_ms = now;
        tof_front_valid   = true;
#if MCEN_WAVESHARE_CAN
        testRange.distance(now,tof_front_mm);
#endif
        return;
    }




    // ----------------------------------------------------------
    // IR Left (Node2)
    // ----------------------------------------------------------
    if (id == CAN_TOF_LEFT && len == 2)
    {
        ir_left_mm      = (float)(data[0] | (data[1] << 8));
        ir_left_valid   = true;
        ir_left_last_ms = now;
        return;
    }

    // ----------------------------------------------------------
    // IR Right (Node2)
    // ----------------------------------------------------------
    if (id == CAN_TOF_RIGHT && len == 2)
    {
        ir_right_mm      = (float)(data[0] | (data[1] << 8));
        ir_right_valid   = true;
        ir_right_last_ms = now;
        return;
    }

    // ----------------------------------------------------------
    // IMU Tilt (roll/pitch)
    // ----------------------------------------------------------
    if (id == CAN_IMU_TILT && len == 4)
    {
        int16_t r10 = data[0] | (data[1] << 8);
        int16_t p10 = data[2] | (data[3] << 8);
        if (abs((int)r10) > 1800 || abs((int)p10) > 1800) { imu_fresh = false; return; }

        imu_roll_deg  = ROBOT_IMU_MOUNT.roll(r10 * 0.1f);
        imu_pitch_deg = ROBOT_IMU_MOUNT.pitch(p10 * 0.1f);

        imu_last_ms = millis();
        imu_fresh   = true;
        return;
    }

    // ----------------------------------------------------------
    // RC presence / authority
    // ----------------------------------------------------------
    // Discard pre-BOOT-completion authority packets; never queue a selection.
#if MCEN_WAVESHARE_CAN
    if (robotModeIs(RobotMode::BOOT) && (id == CAN_RC_PACKET || id == CAN_RC_DIAG ||
        id == CAN_MISSION_SELECT || id == CAN_MISSION_START || id == CAN_ABORT_MISSION)) return;
#endif
    // A late packet must not silently renew an already expired RC session.
    if ((id == CAN_RC_PACKET || id == CAN_RC_DIAG) && rcModeSelected()
        && !rcInputsFresh(now)) { disarmRC(); return; }
    if (id == CAN_RC_PACKET && ENABLE_RC) {
        if (len != 8 || data[4] != 1) { disarmRC(); return; }
        const int x = int16_t((data[0] << 8) | data[1]);
        const int y = int16_t((data[2] << 8) | data[3]);
        if (abs(x) > 1000 || abs(y) > 1000) { disarmRC(); return; }
        rcAxesNeutral = abs(x) <= 32 && abs(y) <= 32;
        if (!rcAxesNeutral) neutralReleased = rcArmEdge = false;
        gp.x = x * 127 / 1000;
        gp.y = y * 127 / 1000;
        axesReceived = true;
        markRcFresh();
        return;
    }
    if (id == CAN_RC_DIAG && ENABLE_RC) {
        if (len != 8 || data[6] != 1 || (data[0] & 2)) { disarmRC(); return; }
        const bool oldA = gp.btnA;
        gp.connected = true;
        gp.btnA = data[0] & 1;
        gp.lastRxMs = now;
        rcDiagNeutral = abs(int8_t(data[2])) <= 4 && abs(int8_t(data[3])) <= 4;
        if (!rcDiagNeutral) neutralReleased = rcArmEdge = false;
        // One-shot selection flag in the previously reserved diagnostic byte.
        // A request denied here cannot be renewed by ordinary periodic input.
        if (data[7] & 1) {
            rcRequestSelection(now);
        } else if (robotModeIs(RobotMode::RC_SELECTED) && gp.btnA && !oldA && rcDiagNeutral) {
            rcArmEdge = true;
        }
        return;
    }
    // ----------------------------------------------------------
    // Mission abort (Supervisor / Pi)
    // ----------------------------------------------------------
    if (id == CAN_ABORT_MISSION)
    {
        disarmRC();
        g_selectedMission = MISSION_NONE;
        if (g_mission.active)
        {
            if (DBG_MQTT_CMD)
                Serial.println(F("[MISSION] Abort requested (SUPERVISOR)"));

            missionAbort(ABORT_SUPERVISOR);
        }
        return;
    }

    // ==========================================================
    // NEW: Mission advisory select (NO MOTION)
    // 0x210 : "Prepare / preview this mission"
    // ==========================================================
    if (id == CAN_MISSION_SELECT) {
        g_selectedMission = MISSION_NONE;
        if (len != 1 || data[0] == MISSION_NONE || !robotModeIs(RobotMode::STBY) || data[0] >= MISSION_COUNT ||
            !supportedPlan(static_cast<MissionID>(data[0]))) return;
#if MCEN_WAVESHARE_CAN
        if (Stand::stopping || Stand::unexpected.latched) return;
#endif
        g_selectedMission = static_cast<MissionID>(data[0]);
        selectedAt = now;
        muppet_can_send(mcp, CAN_MISSION_ACK, data, 1);
        return;
    }
    if (id == CAN_MISSION_START) {
        const MissionID selected = g_selectedMission;
        g_selectedMission = MISSION_NONE; // consume even on mismatch
        if (len != 2 || data[1] != 1 || selected == MISSION_NONE || data[0] != selected ||
            now - selectedAt > SELECT_MS || !robotModeIs(RobotMode::STBY)) return;
        startMission(selected);
    }

}

// -----------------------------------------------------------------------------
// CAN RX pump
// -----------------------------------------------------------------------------
static void can_rx_pump() {
  // Adafruit MCP2515 returns DLC 0 for both idle and empty frames.
  // Only idle sets packetId() to -1. Never alias an extended ID to a command.
  for (unsigned i = 0; i < 8; ++i) {
    const int len = mcp.parsePacket();
    const long id = mcp.packetId();
    if (id < 0) break;
    if (mcp.packetRtr() || len < 0 || len > 8) continue;
#if MCEN_WAVESHARE_CAN
    // Match the complete identifier before narrowing. Extended supervisor
    // traffic must never be interpreted as standard MUPPET commands.
    const long axis = id >> 5;
    const bool driveFrame = axis == Stand::ids[0] || axis == Stand::ids[1];
    if (mcp.packetExtended() != (driveFrame && GONZO_ODRIVE_EXTENDED)) continue;
#else
    if (mcp.packetExtended()) continue;
#endif
    if (!len && id != CAN_ESTOP_COMMAND && id != CAN_ESTOP_CLEAR) continue;
    uint8_t buf[8] = {};
    for (int j = 0; j < len; ++j) buf[j] = (uint8_t)mcp.read();
#if MCEN_WAVESHARE_CAN
    ++receivedFrames;
#endif
    if (id == CAN_NODE_QUERY) {
        uint8_t reply[8];
        if (MuppetVersion::respond(1, buf, len, reply))
            muppet_can_send(mcp, CAN_NODE_REPLY, reply, sizeof reply);
    }
    onCanFrame(id, buf, len);
    ledFlashRx();
    if (id == CAN_ESTOP_COMMAND || id == CAN_IMU_TILT || id == CAN_TOF_FRONT || id == CAN_TOF_FRONT_SAMPLE ||
        id == CAN_RC_DIAG || id == CAN_RC_PACKET || id == CAN_MISSION_START || id == CAN_ESTOP_CLEAR) break;
  }
}

// -----------------------------------------------------------------------------
// Telemetry + CAN
// -----------------------------------------------------------------------------

static bool canSendNonCritical()
{
    // Skip if peer is shaky or RC active
    if (!peer_last_ms) return false;
    if (millis() - peer_last_ms > (PEER_TIMEOUT_MS / 2)) return false;
    return true;
}

// -----------------------------------------------------------------------------
// Stepper VBAT CAN publisher (used only on stepper robots)
// -----------------------------------------------------------------------------
static void publishStepperVbat2Hz()
{
#if ROBOT_USE_STEPPER
    static uint32_t lastTxMs = 0;
    uint32_t now = millis();

    if (now - lastTxMs < 500)   // 2 Hz
        return;

    lastTxMs = now;

    // vbat_volts should already be updated from Tic
    // (either cached or freshly read)
    uint8_t b[4];
    memcpy(b, &vbat_volts, sizeof(float));

    muppet_can_send(mcp, CAN_POWER_VBAT, b, 4);

    if (DBG_CAN_TX) {
        Serial.print(F("[CAN TX] VBAT (STEPPER)="));
        Serial.println(vbat_volts, 2);
    }
#endif
}

// -----------------------------------------------------------------------------
// Basic odometry publisher
// -----------------------------------------------------------------------------
void publish_basic_odometery (void) {
  uint32_t now = millis();
  if (now - lastAvgDistSendMs >= 250) {
    lastAvgDistSendMs = now;

    uint8_t buf[4];
    memcpy(buf, &odom_avg_dist_m, sizeof(float));
    muppet_can_send(mcp, CAN_AVG_DISTANCE, buf, 4);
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
  muppet_can_send(mcp, CAN_NODE1_HEARTBEAT, b, 1);
    uint8_t mode = static_cast<uint8_t>(robotMode());
    muppet_can_send(mcp, CAN_SYSTEM_MODE, &mode, 1);
    // Read-only report of the exact reset gates, even while ESTOP suppresses
    // active tilt monitoring. Keep legacy 0x102 fault mask in byte zero.
    const bool imuAvailable = imu_fresh && now - imu_last_ms <= IMU_TIMEOUT_MS &&
                              isfinite(imu_roll_deg) && isfinite(imu_pitch_deg);
    uint8_t flags = bumperTriggered ? SafetyStatus::Bumper : 0;
    if (!imuAvailable) flags |= SafetyStatus::ImuUnavailable;
    else if (!tiltReady(now)) flags |= SafetyStatus::TiltUnsafe;
    if (tiltFaultLatch) flags |= SafetyStatus::TiltLatched;
    if (faultBeforeStop) flags |= SafetyStatus::PriorFault;
    uint8_t status[8];
    SafetyStatus::pack(status, g_systemFaultBits, robotMode(), flags,
                       imuAvailable ? int16_t(lroundf(imu_roll_deg * 10)) : 0,
                       imuAvailable ? int16_t(lroundf(imu_pitch_deg * 10)) : 0);
    muppet_can_send(mcp, CAN_SYSTEM_FAULTS, status, sizeof(status));
#if MCEN_WAVESHARE_CAN
    if (Stand::driveDiag.reason != GonzoBoot::Reason::None &&
        (g_systemFaultBits & (FAULT_BIT_UNAUTHORIZED_DRIVE | FAULT_BIT_DRIVE_STARTUP | FAULT_BIT_DRIVE_SAFETY))) {
        uint8_t diag[8];
        Stand::driveDiag.pack(diag);
        muppet_can_send(mcp, GonzoBoot::diagCanId, diag, sizeof(diag));
    }
#endif
  ledFlashTx();
}

// Report in Loop
static void reportTaskStats1Hz()
{
    static uint32_t last_ms = 0;
    if (millis() - last_ms < 1000) return;
    last_ms = millis();
    if (DBG_TASK) {
        Serial.println(F("\n[TASK PROFILER] us (min / avg / max)"));

        for (int i = 0; i < TASK_COUNT; i++) {
            TaskStats &s = taskStats[i];
            if (s.count == 0) continue;

            uint32_t avg = s.total_us / s.count;
            Serial.print(F("  "));
            Serial.print(i);
            Serial.print(F(": "));
            Serial.print(s.min_us);
            Serial.print(F(" / "));
            Serial.print(avg);
            Serial.print(F(" / "));
            Serial.println(s.max_us);

            s = {}; // reset each second
        }

        uint32_t loop_avg = loop_total_us / max(1u, loop_count);
        Serial.print(F("  LOOP: "));
        Serial.print(loop_min_us);
        Serial.print(F(" / "));
        Serial.print(loop_avg);
        Serial.print(F(" / "));
        Serial.println(loop_max_us);
    }
    loop_min_us = UINT32_MAX;
    loop_max_us = 0;
    loop_total_us = 0;
    loop_count = 0;
}

static void waitForSerial(uint32_t timeout_ms = 6000)
{
    uint32_t start = millis();
    while (!Serial && (millis() - start) < timeout_ms)
    {
        delay(10);
    }
}

// -----------------------------------------------------------------------------
// SETUP
// -----------------------------------------------------------------------------
void setup() {
  Wire.begin();
  Serial.begin(115200);
  waitForSerial(6000);

  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);

#if MCEN_WAVESHARE_CAN
  pinMode(PIN_BUMPER_LEFT, INPUT_PULLUP);
  pinMode(PIN_BUMPER_RIGHT, INPUT_PULLUP);
  // First poll follows CAN initialization.
#else
  pinMode(PIN_BUMPER_PWR, OUTPUT);
  pinMode(PIN_BUMPER_IN, INPUT_PULLUP);
  digitalWrite(PIN_BUMPER_PWR, LOW);

#endif
  Serial.print(F("[BOOT] Node1 FW "));
  Serial.print(MuppetVersion::code >> 12);
  Serial.print('.');
  Serial.print((MuppetVersion::code >> 8) & 15);
  Serial.print('.');
  Serial.println(MuppetVersion::code & 255);
  Serial.print(F("[BOOT] Robot: "));
  Serial.println(ROBOT.name);

#if MCEN_WAVESHARE_CAN
  // Poll RX. GPIO8 is reserved for INT. Do not initialize the default SPI port.
  const bool pinsOK = SPI1.setRX(WaveshareCAN::miso) &&
                      SPI1.setTX(WaveshareCAN::mosi) && SPI1.setSCK(WaveshareCAN::sck);
  mcp.setClockFrequency(WaveshareCAN::crystalHz);
  Serial.printf("[CANSimple] %s, %s identifiers\n",
                GONZO_ODRIVE_LEGACY_056 ? "0.5.6" : (GonzoDrive::pollEncoders ? "S1" : "MKS legacy"),
                GONZO_ODRIVE_EXTENDED ? "29-bit" : "11-bit");
  Serial.println(F("[GONZO] Stand profile. RC selection disarmed; TEST 6 RPM, one turn. RC maximum unchanged."));
  const bool canOK = pinsOK && mcp.begin(MUPPET_CAN_BAUD);
#else
  const bool canOK = muppet_can_begin(mcp);
#endif
  if (!canOK) {
    Serial.println(F("[CAN] init FAIL"));
    while (1) {
      digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
      delay(300);
    }
  }
  Serial.println(F("[CAN] init OK @ 250kbit"));

#if !MCEN_WAVESHARE_CAN
  Serial.println(F("[DRIVE] init..."));
  driveBegin();
  driveStop();
  Serial.println(F("[DRIVE] init done"));


#endif
#if MCEN_WAVESHARE_CAN
  Stand::startup.begin(millis());
  robotSetMode(RobotMode::BOOT);
  Serial.println(F("[BOOT] 15 s passive drivetrain startup window"));
#else
  robotSetMode(RobotMode::STBY);
#endif
  pose_x_m = 0.0f;
  pose_y_m = 0.0f;
  pose_theta_deg = imu_heading_deg;
  pose_prev_odom_dist_m = 0.0f;

}

// -----------------------------------------------------------------------------
// LOOP — Node 1 Main Scheduler
//
// Control philosophy:
//   1) Ingest inputs (CAN, UI, sensors)
//   2) Update safety + fault state
//   3) Generate motion intents (RC / Mission / Sentinel)
//   4) Resolve motion authority (single winner)
//   5) Apply motion exactly once
//   6) Service drive backend + odometry
//   7) Publish telemetry + UI
//
// Order is intentional. Do not reshuffle casually.
// -----------------------------------------------------------------------------

void loop()
{
    uint32_t loop_start_us = micros();
    
#if MCEN_WAVESHARE_CAN
    bumper_poll(); // sample before processing any clear or reset request
#endif
    // 1) CAN RX
    TASK_BEGIN(TASK_CAN_RX);
    can_rx_pump();
    TASK_END(TASK_CAN_RX);

    const uint32_t now = millis();

    if (g_selectedMission != MISSION_NONE && now - selectedAt > SELECT_MS)
        g_selectedMission = MISSION_NONE;

    // 2) Safety
    TASK_BEGIN(TASK_SAFETY);
    updateSafety();
#if MCEN_WAVESHARE_CAN
    Stand::service(millis());
    Stand::serviceStartup(millis());
#endif
    TASK_END(TASK_SAFETY);

#if MCEN_WAVESHARE_CAN
    static uint32_t lastReport = 0;
    if (now - lastReport >= 1000) {
        lastReport = now;
        Serial.printf("[GONZO RX] frames=%lu mode=%u encoder1=%d encoder2=%d bumper=%d roll=%.1f pitch=%.1f fresh=%d\n",
                      (unsigned long)receivedFrames, (unsigned)robotMode(),
                      enc1_valid && now - enc1_last_ms < ENC_WD_TIMEOUT_MS,
                      enc2_valid && now - enc2_last_ms < ENC_WD_TIMEOUT_MS,
                      bumperTriggered, imu_roll_deg, imu_pitch_deg,
                      imu_fresh && now - imu_last_ms <= IMU_TIMEOUT_MS);
    }

#endif
    // 3) UI inputs
    TASK_BEGIN(TASK_UI);
    ledUpdate();
#if !MCEN_WAVESHARE_CAN
    bumper_poll();
#endif
    TASK_END(TASK_UI);

    // 4) Motion intents
    TASK_BEGIN(TASK_INTENT);
    rcHandleArming(); 
    rc_drive_update();
    missionTick();
    SentinelResult s = sentinel_tick();
    sentinelActive = !s.done;
    if (!s.done)
    {
        g_intent_sentinel.vL = s.vL;
        g_intent_sentinel.vR = s.vR;
        g_last_sentinel_ms   = now;
    }
    TASK_END(TASK_INTENT);

    // RC expiry is enforced in rcHandleArming and at the output gate.
    // 5) Authority
    TASK_BEGIN(TASK_AUTH);
    updateMotionAuthority(millis());
    TASK_END(TASK_AUTH);

    // 6) Apply motion
    TASK_BEGIN(TASK_APPLY);
    applyMotionAuthority(millis());
    TASK_END(TASK_APPLY);

    // 7) Drive backend
    TASK_BEGIN(TASK_DRIVE);
    driveTick();
    TASK_END(TASK_DRIVE);
    flushGate();
#if MCEN_WAVESHARE_CAN
    // The stage notification is observational: transmit only after the
    // commanded zero has passed the final output gate.
    if (speedRecoveryStagePending) {
        const uint8_t stage=speedRecoveryStagePending;
        speedRecoveryStagePending=0;
        if (g_mission.active && currentMission==MISSION_TEST)
            Stand::report(stage,speedRecoveryDetail);
    }
#endif

    // 8) Stepper odometry
#if ROBOT_USE_STEPPER
    TASK_BEGIN(TASK_STEPPER_ODOM);
    updateStepperOdometry();
    TASK_END(TASK_STEPPER_ODOM);
#endif

    // 9) Core odom
    TASK_BEGIN(TASK_ODOM);
    odomUpdate40Hz();
    TASK_END(TASK_ODOM);


#if ROBOT_USE_STEPPER
    debugStepperOdometry1Hz();
    debugOdomMeters1Hz();
#endif

    // 10) Local mapping / semantic
    TASK_BEGIN(TASK_BUBBLE);
    updateIrTimeout();
    bubbleMapUpdate();
    intentDeltaMonitor(now);
    TASK_END(TASK_BUBBLE);

    // 11) Telemetry
    TASK_BEGIN(TASK_TELEM);
    txHeartbeat();
    publish_basic_odometery();
    publish_1Hz_diagnostics();
    publish_2Hz_pose();
    TASK_END(TASK_TELEM);



      bool peer_ok = (peer_last_ms && (now - peer_last_ms < PEER_TIMEOUT_MS));
      if (peer_last_ms && (now - peer_last_ms >= PEER_TIMEOUT_MS)) {
          static uint32_t lastPrint = 0;
          if (now - lastPrint > 1000) {
              lastPrint = now;
              Serial.print(F("[PEER] LOST age="));
              Serial.print(now - peer_last_ms);
              Serial.println(F(" ms"));
          }
      }

    if (DBG_SENSORS) {
        static uint32_t last_tof_dbg_ms = 0;
        if (millis() - last_tof_dbg_ms > 500)   // ~2 Hz
        {
            last_tof_dbg_ms = millis();

            Serial.printf(
                "[TOF] F: %.2fmm L: %.2fmm R: %.2fmm | soft=%u hard=%u | sentFresh=%d\n",
                tof_front_valid ? (float)tof_front_mm : -1.0f,
                tof_left_valid  ? (float)tof_left_mm  : -1.0f,
                tof_right_valid ? (float)tof_right_mm : -1.0f,
                TOF_SOFT_ZONE_MM,
                TOF_HARD_STOP_MM,
                (millis() - g_last_sentinel_ms) < SENTINEL_FRESH_MS
            );
        }
    }

    // Loop timing
    uint32_t loop_dt = micros() - loop_start_us;
    loop_min_us = min(loop_min_us, loop_dt);
    loop_max_us = max(loop_max_us, loop_dt);
    loop_total_us += loop_dt;
    loop_count++;
    reportTaskStats1Hz();

  if (canSendNonCritical()) {
    publish_2Hz_pose();
    sendWallFollowTelemetryIfNeeded();
    updateVbat();
    publishStepperVbat2Hz();
  }
}
