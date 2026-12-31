// ============================================================================
// robot_defs.h — Unified Robot Configuration + Compile-Time Feature Flags
// MUPPET Robotics Architecture
// ============================================================================
//
// Project-level robot selection must be defined in the .ino BEFORE including:
//
//   #define MUPPET_ROBOT_ROBIN
//   #include "robots_def.h"
//
// Valid selectors:
//   MUPPET_ROBOT_SCOOTER
//   MUPPET_ROBOT_ROBIN
//   MUPPET_ROBOT_PEPE
//   MUPPET_ROBOT_ELECTRIC_MAYHEM
//   MUPPET_ROBOT_GONZO
//
// ============================================================================

#pragma once
#include <stdint.h>
#include "drive_addresses.h"

// ----------------------------------------------------------------------------
// Robot Identity Enum
// ----------------------------------------------------------------------------
enum class RobotId : uint8_t {
    ROBOT_SCOOTER = 0,
    ROBOT_ROBIN,
    ROBOT_PEPE,
    ROBOT_ELECTRIC_MAYHEM,
    ROBOT_GONZO = 4,
};

// ----------------------------------------------------------------------------
// Drive Backend Enum (exactly one per robot)
// ----------------------------------------------------------------------------
enum class DriveBackend : uint8_t {
    ODRIVE = 0,
    STEPPER
};


// ----------------------------------------------------------------------------
// Robot Configuration Struct (runtime values)
// ----------------------------------------------------------------------------
struct RobotConfig {
    RobotId     id;
    const char *name;

    // Geometry / Drive Scaling
    float wheelbase_m;
    float mm_per_turn;

    // Tilt thresholds (deg)
    float tilt_warn_deg;
    float tilt_fault_deg;

    // Heading PID scale used by ACT_DRIVE_DIST
    float heading_kp;

    // Drive backend
    // Drive backend (exactly one)
    DriveBackend drive_backend;


    // Sensor presence (runtime flags)
    bool has_imu;
    bool has_tof_front;
    bool has_bumper;
    bool has_nav_gps;
    bool has_rc_gamepad;

    // Mission support
    bool allow_magellan;
    bool allow_indoor_sbc;

    // --------------------------------------------------------------------
    // *** Motion profile additions (Node1 uses all of these) ***
    // --------------------------------------------------------------------

    // Stall detection
    float    stall_cmd_threshold;      // minimum command effort considered “motion expected”
    float    stall_vel_threshold_mps;  // velocity below which robot is considered stalled
    uint32_t stall_detect_ms;          // duration-of-stall to trigger abort

    // Speed profile (REV units per second for ODrive)
    float max_speed_rev;
    float min_speed_rev;

    // Distance-based accel/decel ramps (meters)
    float accel_distance_m;
    float decel_distance_m;
};


// ============================================================================
// Robot Presets
// ============================================================================

// ---------------- Scooter ----------------
constexpr RobotConfig ROBOT_SCOOTER_CFG = {
    RobotId::ROBOT_SCOOTER,
    "Scooter",

    0.286f,
    534.4f,

    15.0f, 25.0f,
    0.015f,

    DriveBackend::ODRIVE,

    true, true, true,   // imu, tof, bumper
    true, true,         // gps, gamepad
    true, true,         // magellan, sbc

    // Stall + motion profile (Scooter-tuned)
    0.05f,      // stall_cmd_threshold
    0.02f,      // stall_vel_threshold_mps
    300,        // stall_detect_ms

    4.0f,       // max_speed_rev
    0.5f,       // min_speed_rev
    0.25f,      // accel_distance_m
    0.25f       // decel_distance_m
};

// ---------------- Robin ----------------
constexpr RobotConfig ROBOT_ROBIN_CFG = {
    RobotId::ROBOT_ROBIN,
    "Robin",

    0.150f,
    534.4f,

    15.0f, 25.0f,
    0.015f,

    DriveBackend::ODRIVE,

    true, true, true,
    false, true,         // no GPS
    true, true,

    // Stall/motion defaults — same as Scooter for now
    0.05f,
    0.02f,
    300,

    4.0f,
    0.5f,
    0.20f,               // slightly shorter ramps for tiny robot
    0.20f
};

// ---------------- Pepe ----------------
constexpr RobotConfig ROBOT_PEPE_CFG = {
    RobotId::ROBOT_PEPE,
    "Pepe",

    // Geometry
    0.260f,     // wheelbase_m
    309.0f,     // mm_per_turn (≈ 3-7/8" wheel)

    // Tilt
    15.0f, 25.0f,

    // Heading correction
    0.015f,

    // Drive backend
    DriveBackend::STEPPER,

    // Sensors
    true, true, true,     // imu, tof, bumper
    false, true,          // no GPS, yes RC
    false, true,          // no Magellan, yes SBC

    // Stall detection (good as-is)
    0.16f,     // stall_cmd_threshold (rev/s)
    0.12f,     // stall_vel_threshold_mps
    350,       // stall_detect_ms

    // Speed profile (PHYSICALLY REAL)
    2.00f,     // max_speed_rev  (~0.40 m/s)
    0.20f,     // min_speed_rev  (~0.06 m/s)

    // Distance-based accel/decel
    0.10f,     // accel_distance_m
    0.10f      // decel_distance_m
};

// ---------------- Electric Mayhem ----------------
constexpr RobotConfig ROBOT_ELECTRIC_MAYHEM_CFG = {
    RobotId::ROBOT_ELECTRIC_MAYHEM,
    "Electric Mayhem",

    0.350f,
    600.0f,

    15.0f, 25.0f,
    0.015f,

    DriveBackend::ODRIVE,

    true, true, true,
    true, true,
    true, false,

    // Larger robot → heavier accelerations
    0.05f,
    0.02f,
    300,

    4.5f,
    0.6f,
    0.35f,
    0.35f
};


// ============================================================================
// Macro Translation Layer (PROJECT macros → INTERNAL macros)
// ============================================================================

// Select a named mechanical setup separately from the robot electronics.
// Track is measured between wheel centers. Ratio is motor turns per wheel turn.
struct DriveGeometry {
    float diameter_mm;
    float track_mm;
    float motor_turns_per_wheel_turn;
    constexpr float mmPerMotorTurn() const {
        return 3.14159265358979323846f * diameter_mm / motor_turns_per_wheel_turn;
    }
};
// Gonzo SPIN (Feather RP2040 CAN). Upstream devices remain visible on
// every mux channel. The two range sensors share the 7-bit address 0x29.
namespace GonzoSpin {
constexpr uint8_t bno085 = 0x4A;
constexpr uint8_t qwiicBuzzer = 0x34;
constexpr uint8_t pca9548a = 0x70;
constexpr uint8_t frontVL53L4CD = 2;
constexpr uint8_t unmountedVL53L1X = 0; // diagnostics only, no left/right CAN ID
constexpr uint32_t busHz = 400000;
static_assert(frontVL53L4CD < 8 && unmountedVL53L1X < 8 &&
              frontVL53L4CD != unmountedVL53L1X, "Invalid Gonzo range channels");
}

constexpr DriveGeometry GONZO_HOVERBOARD_65 = {6.5f * 25.4f, 300.0f, 1.0f};
// Add another named geometry above and select it here when wheels change.
constexpr DriveGeometry GONZO_GEOMETRY = GONZO_HOVERBOARD_65;
static_assert(GONZO_GEOMETRY.track_mm > 0 && GONZO_GEOMETRY.diameter_mm > 0 &&
              GONZO_GEOMETRY.motor_turns_per_wheel_turn > 0, "Invalid Gonzo geometry");
constexpr float GONZO_TILT_WARN_DEG = 15.0f;
constexpr float GONZO_TILT_FAULT_DEG = 30.0f;
static_assert(GONZO_TILT_WARN_DEG > 0 && GONZO_TILT_WARN_DEG < GONZO_TILT_FAULT_DEG,
              "Gonzo warning must precede tilt fault");

// Gonzo CANSimple only. Select the pair explicitly from both drives' configuration.
// Firmware generation and CAN identifier width are independent. No active probing.
#ifndef GONZO_ODRIVE_LEGACY_056
#define GONZO_ODRIVE_LEGACY_056 0
#endif
#ifndef GONZO_ODRIVE_EXTENDED
#define GONZO_ODRIVE_EXTENDED 0
#endif
static_assert(GONZO_ODRIVE_LEGACY_056 == 0 || GONZO_ODRIVE_LEGACY_056 == 1);
static_assert(GONZO_ODRIVE_EXTENDED == 0 || GONZO_ODRIVE_EXTENDED == 1);
static_assert(!GONZO_ODRIVE_EXTENDED || GONZO_ODRIVE_LEGACY_056,
              "Extended IDs are only offered for legacy CANSimple");

namespace GonzoDrive {
enum class Firmware { MksLegacy, Legacy056, S1 };
constexpr Firmware firmware = GONZO_ODRIVE_LEGACY_056 ? Firmware::Legacy056 : Firmware::MksLegacy;
using FleetDrive::port;
using FleetDrive::starboard;
// Commission separately via USB. These reservations do not program the drives.
constexpr uint8_t unusedPort = 62, unusedStarboard = 61;
// Gonzo 6S panel alerts in displayed tenths of a volt.
constexpr int warningDecivolts = 224, criticalDecivolts = 198;
static_assert(criticalDecivolts > 0 && criticalDecivolts < warningDecivolts);
constexpr uint8_t voltageAxis = port;
constexpr uint16_t voltageId = (voltageAxis << 5) | 0x17;
constexpr uint32_t heartbeatMs = 1000, timeoutMs = heartbeatMs + 500;
constexpr uint32_t voltagePollMs = 900, voltageExpiryMs = 3000;
constexpr bool pollEncoders = firmware == Firmware::S1;
constexpr bool pollIdleVoltage = true;
static_assert(port < 63 && starboard < 63 && unusedPort < 63 && unusedStarboard < 63);
static_assert(port != starboard && port != unusedPort && port != unusedStarboard &&
              starboard != unusedPort && starboard != unusedStarboard && unusedPort != unusedStarboard);
static_assert(voltageAxis == port || voltageAxis == starboard);
static_assert(heartbeatMs > 0 && timeoutMs > heartbeatMs && voltageExpiryMs > timeoutMs);
}

// Stand profile, based on the DATA121 unloaded USB trace. Not road calibration.
constexpr uint16_t GONZO_RAMP_MS = 5000;
constexpr uint16_t GONZO_HOLD_MS = 1000;
constexpr uint16_t GONZO_SETTLE_MS = 1000;
constexpr uint16_t GONZO_TEST_MS = 2 * GONZO_RAMP_MS + GONZO_HOLD_MS + GONZO_SETTLE_MS;
constexpr float GONZO_LONG_RANGE_MAX_RPS = 1.0f; // owner limit: 60 RPM, future SBC4/5
constexpr float GONZO_STAND_RPS = GONZO_LONG_RANGE_MAX_RPS; // existing profile-wide cap, TEST is lower
constexpr RobotConfig ROBOT_GONZO_CFG = {
    RobotId::ROBOT_GONZO, "Gonzo",
    GONZO_GEOMETRY.track_mm / 1000.0f, GONZO_GEOMETRY.mmPerMotorTurn(),
    GONZO_TILT_WARN_DEG, GONZO_TILT_FAULT_DEG, 0,
    DriveBackend::ODRIVE,
    true, true, true, false, true, // Node 2 tilt/range, bumper and RC
    false, false,
    0.20f, 0.02f, 500, // provisional stall thresholds for stand validation
    GONZO_STAND_RPS, 0, 0, 0
};

#if defined(MUPPET_ROBOT_GONZO) + defined(MUPPET_ROBOT_SCOOTER) + defined(MUPPET_ROBOT_ROBIN) + defined(MUPPET_ROBOT_PEPE) + defined(MUPPET_ROBOT_ELECTRIC_MAYHEM) > 1
#error "Select only one MUPPET robot"
#endif

#if defined(MUPPET_ROBOT_GONZO)
    #define ROBOT_GONZO
#elif defined(MUPPET_ROBOT_SCOOTER)
    #define ROBOT_SCOOTER
#elif defined(MUPPET_ROBOT_ROBIN)
    #define ROBOT_ROBIN
#elif defined(MUPPET_ROBOT_PEPE)
    #define ROBOT_PEPE
#elif defined(MUPPET_ROBOT_ELECTRIC_MAYHEM)
    #define ROBOT_ELECTRIC_MAYHEM
#endif


// ============================================================================
// Active Robot Selection
// ============================================================================

#if defined(ROBOT_SCOOTER)
constexpr RobotConfig ROBOT = ROBOT_SCOOTER_CFG;
#define ROBOT_ACTIVE_ID ROBOT_SCOOTER

#elif defined(ROBOT_ROBIN)
constexpr RobotConfig ROBOT = ROBOT_ROBIN_CFG;
#define ROBOT_ACTIVE_ID ROBOT_ROBIN

#elif defined(ROBOT_PEPE)
constexpr RobotConfig ROBOT = ROBOT_PEPE_CFG;
#define ROBOT_ACTIVE_ID ROBOT_PEPE

#elif defined(ROBOT_ELECTRIC_MAYHEM)
constexpr RobotConfig ROBOT = ROBOT_ELECTRIC_MAYHEM_CFG;
#define ROBOT_ACTIVE_ID ROBOT_ELECTRIC_MAYHEM

#elif defined(ROBOT_GONZO)
constexpr RobotConfig ROBOT = ROBOT_GONZO_CFG;
#define ROBOT_ACTIVE_ID ROBOT_GONZO
#else
#error "You must define one of: MUPPET_ROBOT_GONZO, MUPPET_ROBOT_SCOOTER, MUPPET_ROBOT_ROBIN, MUPPET_ROBOT_PEPE, MUPPET_ROBOT_ELECTRIC_MAYHEM"
#endif


// ============================================================================
// Compile-Time Feature Macros (Literal 0/1)
// ============================================================================

// ---- Sensors ----
#if defined(ROBOT_GONZO)
    #define ROBOT_HAS_IMU        1
    #define ROBOT_HAS_TOF_FRONT  1
    #define ROBOT_HAS_BUMPER     1
    #define ROBOT_HAS_NAV_GPS    0
    #define ROBOT_HAS_GAMEPAD    1
#elif defined(ROBOT_SCOOTER)
    #define ROBOT_HAS_IMU        1
    #define ROBOT_HAS_TOF_FRONT  1
    #define ROBOT_HAS_BUMPER     1
    #define ROBOT_HAS_NAV_GPS    1
    #define ROBOT_HAS_GAMEPAD    1

#elif defined(ROBOT_ROBIN)
    #define ROBOT_HAS_IMU        1
    #define ROBOT_HAS_TOF_FRONT  1
    #define ROBOT_HAS_BUMPER     1
    #define ROBOT_HAS_NAV_GPS    0
    #define ROBOT_HAS_GAMEPAD    1

#elif defined(ROBOT_PEPE)
    #define ROBOT_HAS_IMU        1
    #define ROBOT_HAS_TOF_FRONT  1
    #define ROBOT_HAS_BUMPER     1
    #define ROBOT_HAS_NAV_GPS    0
    #define ROBOT_HAS_GAMEPAD    1

#elif defined(ROBOT_ELECTRIC_MAYHEM)
    #define ROBOT_HAS_IMU        1
    #define ROBOT_HAS_TOF_FRONT  1
    #define ROBOT_HAS_BUMPER     1
    #define ROBOT_HAS_NAV_GPS    1
    #define ROBOT_HAS_GAMEPAD    1
#endif

// ---- Drive Type ----
// ---- Drive Type ----
#if   defined(ROBOT_SCOOTER) || defined(ROBOT_ROBIN) || defined(ROBOT_ELECTRIC_MAYHEM) || defined(ROBOT_GONZO)
    #define ROBOT_USE_ODRIVE     1
    #define ROBOT_USE_STEPPER    0
#elif defined(ROBOT_PEPE)
    #define ROBOT_USE_ODRIVE     0
    #define ROBOT_USE_STEPPER    1
#endif



// Fixed mounting geometry only. Preserve gravity at startup, even on a slope.
struct ImuMount {
    float rollOffsetDeg, pitchOffsetDeg;
    bool invertRoll, invertPitch;
    static constexpr float axis(float deg, float offset, bool invert) {
        const float angle = (invert ? -deg : deg) + offset;
        return angle > 180.f ? angle - 360.f : angle < -180.f ? angle + 360.f : angle;
    }
    constexpr float roll(float deg) const { return axis(deg, rollOffsetDeg, invertRoll); }
    constexpr float pitch(float deg) const { return axis(deg, pitchOffsetDeg, invertPitch); }
};
#if defined(ROBOT_GONZO)
// Component side up on bench. Verify axis signs after installation.
constexpr ImuMount ROBOT_IMU_MOUNT{0.f, 0.f, false, false};
#else
constexpr ImuMount ROBOT_IMU_MOUNT{180.f, 0.f, false, true};
#endif

// ---- Mission Authorization ----
#if defined(ROBOT_GONZO)
    #define ROBOT_ALLOW_MAGELLAN 0
    #define ROBOT_ALLOW_SBC      0
#elif defined(ROBOT_SCOOTER) || defined(ROBOT_ROBIN)
    #define ROBOT_ALLOW_MAGELLAN 1
    #define ROBOT_ALLOW_SBC      1
#elif defined(ROBOT_PEPE)
    #define ROBOT_ALLOW_MAGELLAN 0
    #define ROBOT_ALLOW_SBC      1
#elif defined(ROBOT_ELECTRIC_MAYHEM)
    #define ROBOT_ALLOW_MAGELLAN 1
    #define ROBOT_ALLOW_SBC      0
#endif


// ============================================================================
// Compile-Time Validation
// ============================================================================

static_assert(
    (ROBOT_USE_ODRIVE ^ ROBOT_USE_STEPPER),
    "RobotConfig error: exactly one drive backend must be selected"
);


// ============================================================================
// End
// ============================================================================
