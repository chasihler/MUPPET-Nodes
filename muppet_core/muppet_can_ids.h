#pragma once

// =============================================================
// MUPPET ScooterMini — Standard CAN ID Map (v1.1, 11-bit safe)
// All IDs are in 0x000–0x7FF (11-bit standard frames)
// =============================================================

// -------------------------------------------------------------
// 0x100–0x10F : System / Heartbeats
// -------------------------------------------------------------
// 0x100–0x10F : System / Heartbeats

static constexpr uint16_t CAN_SYSTEM_FAULTS     = 0x102;   // legacy 1-byte mask or v1 8-byte safety snapshot
static constexpr uint16_t CAN_SYSTEM_MODE       = 0x103;   // mode byte: 0..6 unchanged, 7 = RC_SELECTED (disarmed)
static constexpr uint16_t CAN_SYSTEM_RESET      = 0x104;   // safety reset commands (e.g. tilt)

static constexpr uint16_t CAN_ESTOP_COMMAND     = 0x10A;   // Pi → Node1: Emergency Stop
static constexpr uint16_t CAN_ESTOP_CLEAR       = 0x10B;   // Pi → Node1: Clear E-Stop
static constexpr uint16_t CAN_ABORT_MISSION     = 0x10C;   // Pi → Node1: Abort

static constexpr uint16_t CAN_NODE1_HEARTBEAT   = 0x111;    //MCEN 
static constexpr uint16_t CAN_NODE2_HEARTBEAT   = 0x112;    //SPIN — Sensor & Peripheral Interface Node
static constexpr uint16_t CAN_NODE3_HEARTBEAT   = 0x113;    //FENG - Fusion Engine
static constexpr uint16_t CAN_NODE4_HEARTBEAT   = 0x114;    //LISN — LiDAR Sensor Node
static constexpr uint16_t CAN_NODE5_HEARTBEAT   = 0x115;    //UAIN - User & Accessory Interface Node



// -------------------------------------------------------------
// 0x200–0x20F : Mission Control (Node1 <-> Pi)
// -------------------------------------------------------------
static constexpr uint16_t CAN_MISSION_START     = 0x200;
static constexpr uint16_t CAN_MISSION_ACK       = 0x201;
static constexpr uint16_t CAN_MISSION_STATUS    = 0x202;
static constexpr uint16_t CAN_MISSION_COMPLETE  = 0x203;
static constexpr uint16_t CAN_MISSION_FAULT     = 0x204;
//CAN_MISSION_FAULT     = 0x204
static constexpr uint16_t CAN_MISSION_MAX_SPEED = 0x205;
static constexpr uint16_t CAN_MISSION_OVERRIDE  = 0x206;
static constexpr uint16_t CAN_MISSION_WARNING   = 0x207; // one-byte bitmask: bit 3 = ODOMETER_WARNING
// Event-only first-failure diagnostic, additive to existing mission codes.
// v1: [1, site, abort reason, gatebits, selected authority, rechecked authority, range quality, raw]
// gatebits: 1=range, 2=IMU, 4=port encoder, 8=starboard encoder, 16=axis HB/error,
// 32=bumper, 64=fault/tilt latch, 128=range pending
static constexpr uint16_t CAN_MISSION_DIAGNOSTIC = 0x209;
// v1: [1, site, range sample age, pending status age, IMU age, port enc age,
// starboard enc age, range failures]. Ages are 10 ms units, 255 unknown/saturated.
static constexpr uint16_t CAN_MISSION_DIAGNOSTIC_AGES = 0x20A;
// v1: [1, site, port HB age, starboard HB age, port state, starboard state,
// flags (1 port error, 2 starboard error, 4 atomic, 8 pending), stand-turn result or 255]
static constexpr uint16_t CAN_MISSION_DIAGNOSTIC_DRIVES = 0x20B;
// -------------------------------------------------------------
// Mission Selection (UI → Node1)
// -------------------------------------------------------------
static constexpr uint16_t CAN_MISSION_SELECT = 0x210;

// -------------------------------------------------------------
// 0x300–0x30F : Remote Control (RC Receiver)
// -------------------------------------------------------------
static constexpr uint16_t CAN_RC_PACKET         = 0x300;   // CH1, CH2, valid
static constexpr uint16_t CAN_RC_OVERRIDE       = 0x301;
static constexpr uint16_t CAN_RC_DIAG           = 0x302; // byte 7 bit 0: one-shot select request

// -----------------------------------------------------------------------------
// Mission semantic events (Phase 2)
// -----------------------------------------------------------------------------

static constexpr uint16_t CAN_MISSION_STEP_START = 0x360;
static constexpr uint16_t CAN_MISSION_STEP_END   = 0x361;
static constexpr uint16_t CAN_MISSION_SUMMARY    = 0x362;
//static constexpr uint16_t CAN_MISSION_FAULT      = 0x363;


static constexpr uint16_t CAN_INTENT_DELTA_EVENT = 0x370;
static constexpr uint16_t CAN_SENTINEL_EVENT     = 0x372;
static constexpr uint16_t CAN_SENTINEL_REASON    = 0x373;
static constexpr uint16_t CAN_WALL_FOLLOW_STATUS = 0x37A;






// -------------------------------------------------------------
// 0x400–0x40F : Node2 Sensors + Aux (unified block)
// -------------------------------------------------------------
// IMU + Navigation
//DO NOT USE 0x400
//static constexpr uint16_t CAN_IMU_HEADING       = 0x400;   // float LE
//static constexpr uint16_t CAN_IMU_CONTROL       = 0x401;   // zero/enable/disable
//static constexpr uint16_t CAN_IMU_RAW           = 0x402;
//static constexpr uint16_t CAN_IMU_HEALTH        = 0x403;

// Slow Sensors (Node2)
static constexpr uint16_t CAN_TOF_FRONT         = 0x414;
static constexpr uint16_t CAN_TOF_LEFT          = 0x415;
static constexpr uint16_t CAN_TOF_RIGHT         = 0x416;
static constexpr uint16_t CAN_TOF_DOWN          = 0x417;
static constexpr uint16_t CAN_TOF_FRONT_STATUS  = 0x418; // legacy split status: version, quality, raw VL53 status
// Atomic front sample v1: [1, distance LE16, quality, raw status, sequence LE16, reserved=0].
// Distance=FFFF unless measured; quality: 0 measured, 1 weak/no return, 2 other invalid, 3 fault.
// Sequence increments on each newly published result; wraps at 65536 and resets on Node 2 reboot.
// Node 2 continues publishing 414/418 unchanged for existing consumers.
static constexpr uint16_t CAN_TOF_FRONT_SAMPLE  = 0x419;

static constexpr uint16_t CAN_GPS_LLA           = 0x4A7;   // lat/lon/alt
static constexpr uint16_t CAN_GPS_STATUS        = 0x4A8;   // fix, sats, hdop

// Aux / Outputs (Node2)
static constexpr uint16_t CAN_BUZZER_COMMAND    = 0x40A;   // tone_id
static constexpr uint16_t CAN_LED_PATTERN       = 0x40B;
static constexpr uint16_t CAN_INDICATOR_CTRL    = 0x40C;

static constexpr uint16_t CAN_NODE2_SENSOR_FAULT = 0x40D;
static constexpr uint16_t CAN_NODE2_SENSOR_MAP   = 0x40E;  // sensors detected

// IMU tilt (Node1 → Pi)
static constexpr uint16_t CAN_IMU_TILT          = 0x409;   // roll/pitch * 10 (int16)

// Tilt hazard event for OGM (Node1 → Pi)
static constexpr uint16_t CAN_TILT_HAZARD_EVENT = 0x40F;   // roll/pitch * 10 (int16)
// -------------------------------------------------------------
// 0x40F–0x41F : Tilt Safety / Hazard (Node1)
// -------------------------------------------------------------
static constexpr uint16_t CAN_TILT_WARNING       = 0x40F;  // roll10, pitch10
static constexpr uint16_t CAN_TILT_FAULT_EVENT   = 0x410;  // roll10, pitch10
static constexpr uint16_t CAN_TILT_HAZARD        = 0x411;  // hazard OGM input

static constexpr uint16_t CAN_TILT_RESET_CMD     = 0x412;  // payload: 0x01
static constexpr uint16_t CAN_ENCODER_FAULT      = 0x413;
// -------------------------------------------------------------
// 0x420 : Bump Safety / Hazard (Node1)
// -------------------------------------------------------------

static constexpr uint16_t CAN_BUMPER_EVENT  = 0x0420;    // choose unused slot (Node1->Node2)
static constexpr uint16_t CAN_STALL_AVOIDANCE_EVENT = 0x442;


// -------------------------------------------------------------
// 0x430 : IMU (Node2)
// -------------------------------------------------------------

// IMU + Navigation
//DO NOT USE 0x400
static constexpr uint16_t CAN_IMU_HEADING       = 0x430;   // float LE
static constexpr uint16_t CAN_IMU_CONTROL       = 0x431;   // zero/enable/disable
static constexpr uint16_t CAN_IMU_RAW           = 0x432;
static constexpr uint16_t CAN_IMU_HEALTH        = 0x433;
static constexpr uint16_t CAN_IMU_CAST_FAST     = 0x436;
static constexpr uint16_t CAN_TARGET_HEADING    = 0x434;
static constexpr uint16_t CAN_DIST_TOTAL        = 0x435;
// -------------------------------------------------------------
// 0x430 : NodRED Nav
// -------------------------------------------------------------

static constexpr uint16_t CAN_AVG_DISTANCE      = 0x440;   // float LE
static constexpr uint16_t CAN_STALL_EVENT       = 0x441;

// -------------------------------------------------------------
// 0x450 : Localization 
// -------------------------------------------------------------
static constexpr uint16_t CAN_POSE_XY       = 0x450;   //    (8 bytes: float x, float y)
static constexpr uint16_t CAN_POSE_THETA    = 0x451; //  (4 bytes: float heading_deg)
static constexpr uint16_t CAN_POSE_SET      = 0x452  ; //    (8 bytes: float x, float y)

// -------------------------------------------------------------
// 0x460 : Node 4 LIDAR 
// -------------------------------------------------------------
static constexpr uint16_t CAN_NODE4_LIDAR_HEARTBEAT   = 0x460;   // 
static constexpr uint16_t CAN_NODE4_LIDAR_CTRL        = 0x461;   // 
// -------------------------------------------------------------
// 0x500–0x50F : Power Telemetry
// -------------------------------------------------------------
static constexpr uint16_t CAN_POWER_VBAT        = 0x500;   // float LE
static constexpr uint16_t CAN_POWER_IBAT        = 0x501;   // float LE
static constexpr uint16_t CAN_POWER_TEMP_MOTOR  = 0x502;
static constexpr uint16_t CAN_POWER_TEMP_ELEC   = 0x503;

// -------------------------------------------------------------
// 0x510–0x51F : Drive / ODrive telemetry
// -------------------------------------------------------------
static constexpr uint16_t CAN_DRIVE_ENCODERS = 0x510;  // L/R position mm (int32 each)

// -------------------------------------------------------------
// 0x600–0x61F : accessory actuators 
// -------------------------------------------------------------
static constexpr uint16_t CAN_ACC_STEPPER_POS = 0x510;  // 0x01 go to position 0, 0x02 go to position 1
static constexpr uint16_t CAN_ACC_STEPPER_ROTATE = 0x511;  // ROTATE REV to FWD -100 to 100 speed, 0 stop 
static constexpr uint16_t CAN_ACC_SERVO1_POS = 0x520;  // SERVO1 set position 0-180 degrees
static constexpr uint16_t CAN_ACC_SERVO2_POS = 0x521;  // SERVO2 set position 0-180 degrees
static constexpr uint16_t CAN_ACC_SERVO3_POS = 0x522;  // SERVO3 set position 0-180 degrees
static constexpr uint16_t CAN_ACC_SERVO4_POS = 0x523;  // SERVO4 set position 0-180 degrees
// Addressed health check v1. Standard data frames, no broadcast.
// Request [node, token]. Response [node, token, state, offered, available, protocol, series:major, build].
// State 0 unknown, 1 ready, 2 degraded, 3 fault. Service bits are node-specific.
static constexpr uint16_t CAN_NODE_QUERY = 0x11C;
static constexpr uint16_t CAN_NODE_REPLY = 0x11D;
