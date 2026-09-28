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
//
// ============================================================================

#pragma once
#include <stdint.h>

// ----------------------------------------------------------------------------
// Robot Identity Enum
// ----------------------------------------------------------------------------
enum class RobotId : uint8_t {
    ROBOT_SCOOTER = 0,
    ROBOT_ROBIN,
    ROBOT_PEPE,
    ROBOT_ELECTRIC_MAYHEM,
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

#if defined(MUPPET_ROBOT_SCOOTER)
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

#else
#error "You must define one of: MUPPET_ROBOT_SCOOTER, MUPPET_ROBOT_ROBIN, MUPPET_ROBOT_PEPE, MUPPET_ROBOT_ELECTRIC_MAYHEM"
#endif


// ============================================================================
// Compile-Time Feature Macros (Literal 0/1)
// ============================================================================

// ---- Sensors ----
#if   defined(ROBOT_SCOOTER)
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
#if   defined(ROBOT_SCOOTER) || defined(ROBOT_ROBIN) || defined(ROBOT_ELECTRIC_MAYHEM)
    #define ROBOT_USE_ODRIVE     1
    #define ROBOT_USE_STEPPER    0
#elif defined(ROBOT_PEPE)
    #define ROBOT_USE_ODRIVE     0
    #define ROBOT_USE_STEPPER    1
#endif



// ---- Mission Authorization ----
#if   defined(ROBOT_SCOOTER) || defined(ROBOT_ROBIN)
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
