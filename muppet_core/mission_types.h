#pragma once
#include <Arduino.h>
#include "muppet_types.h"

// ============================================================================
// Mission step types and enums
// ============================================================================

enum class StallPolicy : uint8_t {
    STALL_IGNORE = 0,
    STALL_ABORT,
    STALL_AVOID
};

enum class CollisionMode : uint8_t {
    COLLISION_NONE = 0,
    COLLISION_SOFT_STOP,
    COLLISION_CONTACT_CREEP,
    COLLISION_STOP_AND_AVOID
};

enum MissionStepFlags : uint8_t {
    STEP_FLAG_NONE = 0,
    STEP_FLAG_WALL_END_IS_SUCCESS = 1 << 0
};


// ============================================================================
// Mission task identifiers
// ============================================================================

enum TaskId {
    TASK_CAN_RX,
    TASK_SAFETY,
    TASK_UI,
    TASK_INTENT,
    TASK_AUTH,
    TASK_APPLY,
    TASK_DRIVE,
    TASK_STEPPER_ODOM,
    TASK_ODOM,
    TASK_BUBBLE,
    TASK_TELEM,
    TASK_OLED,
    TASK_MISC,
    TASK_COUNT
};


// -----------------------------------------------------------------------------
// Mission identifiers (Node-1 canonical)
// -----------------------------------------------------------------------------
// -----------------------------------------------------------------------------
// Mission actions
// -----------------------------------------------------------------------------
enum class MissionAction : uint8_t {
    ACT_NONE = 0,

    ACT_DRIVE_FWD_TIME,
    ACT_WAIT_MS,
    ACT_DRIVE_DIST,
    ACT_TURN_TO_HEADING,
    ACT_TURN_RELATIVE,
    ACT_STOP,
    ACT_BUZZER,
    ACT_ONESHOT,
    ACT_NAV_WAYPOINT,
    ACT_RELOCALIZE,
    ACT_WALL_FOLLOW,
    ACT_EXTERNAL,
    ACT_MOVE_TO_BUMP,
    ACT_END
};


// -----------------------------------------------------------------------------
// Mission step termination
// -----------------------------------------------------------------------------
enum class StepEndReason : uint8_t {
    COMPLETED = 0,
    TIMEOUT,
    COLLISION,
    STALL,
    USER_ABORT,
    FAULT
};


// -----------------------------------------------------------------------------
// Intent deltas (sentinel / intent layer)
// -----------------------------------------------------------------------------
enum class IntentDeltaEvent : uint8_t {
    NONE = 0,
    INTENT_BLOCKED,
    INTENT_DRAGGING,
    INTENT_OVERSHOOT,
    INTENT_HEADING_RESIST,
};


// -----------------------------------------------------------------------------
// Mission abort reasons (Node-1 → UI, Pi, logs)
// -----------------------------------------------------------------------------
enum MissionAbortReason : uint8_t {
    ABORT_UNKNOWN = 0,
    ABORT_STALL,
    ABORT_TIMEOUT,
    ABORT_ESTOP,
    ABORT_IMU_FAULT,
    ABORT_CAN_FAULT,
    ABORT_USER_REQUEST,
    ABORT_TARGET_LOSS,
    ABORT_OVERSHOOT,
    ABORT_SENSOR_LOSS,
    ABORT_SUPERVISOR,
    ABORT_COLLISION,
    ABORT_LOW_BATT,
    ABORT_END_OF_MISSION,
    ABORT_HEADING_SANITY,
    // Additive wire values. Preserve mission codes 0..14 for existing consumers.
    ABORT_VELOCITY_ERROR = 15,
    ABORT_AUTHORITY_ERROR = 16,
    ABORT_ENCODER_FEEDBACK_LOSS = 17,
    ABORT_ODOMETRY_ERROR = 18
};


// -----------------------------------------------------------------------------
// Sentinel reasons (CAN_SENTINEL_REASON)
// -----------------------------------------------------------------------------
enum class SentinelReason : uint8_t {
    NONE                = 0,
    BUMPER_TRIGGERED    = 1,
    TOF_HARD_STOP       = 2,
    TOF_SOFT_LIMIT      = 3,
    WALL_CONFIDENCE_LOW = 4,
    TOF_STALE           = 5,
    MANUAL_OVERRIDE     = 6,
    TOF_SIDE_LIMIT      = 7
};


// -----------------------------------------------------------------------------
// Mission Step Definition
//
// Design rules:
//  - Explicit policy fields remain first-class (stall, collision, contact)
//  - Flags are behavioral modifiers only
//  - Field order is stable to minimize initializer churn
// -----------------------------------------------------------------------------
struct MissionStep
{
    MissionAction action;

    // Core parameters (action-specific meaning)
    float         param;          // distance, angle, etc.
    float         param2;         // wall offset, heading, etc.

    // Execution watchdog / timeout
    uint16_t      durationMs;     // 0 = no timeout

    // Behavioral modifiers (bitmask)
    uint8_t       flags;          // MissionStepFlags

    // Safety & policy controls
    StallPolicy   stallPolicy;    // STALL_ABORT / STALL_IGNORE / STALL_RETRY
    bool          allowContact;   // bumper/contact allowed
    CollisionMode collisionMode;  // collision governor behavior
};

static const char* missionActionToStr(MissionAction a)
{
    switch (a)
    {
        case MissionAction::ACT_NONE:            return "NONE";
        case MissionAction::ACT_DRIVE_FWD_TIME:  return "DRIVE_FWD_TIME";
        case MissionAction::ACT_WAIT_MS:         return "WAIT_MS";
        case MissionAction::ACT_DRIVE_DIST:      return "DRIVE_DIST";
        case MissionAction::ACT_TURN_TO_HEADING: return "TURN_TO_HEADING";
        case MissionAction::ACT_TURN_RELATIVE:   return "TURN_RELATIVE";
        case MissionAction::ACT_STOP:            return "STOP";
        case MissionAction::ACT_BUZZER:          return "BUZZER";
        case MissionAction::ACT_ONESHOT:          return "ONESHOT";
        case MissionAction::ACT_NAV_WAYPOINT:    return "NAV_WAYPOINT";
        case MissionAction::ACT_RELOCALIZE:      return "RELOCALIZE";
        case MissionAction::ACT_WALL_FOLLOW:     return "WALL_FOLLOW";
        case MissionAction::ACT_EXTERNAL:        return "EXTERNAL";
        case MissionAction::ACT_MOVE_TO_BUMP:    return "MOVE_TO_BUMP";
        case MissionAction::ACT_END:              return "END";
        default:                                  return "?";
    }
}