#pragma once

#include <Arduino.h>
#include <Adafruit_MCP2515.h>

// ============================================================================
// ODrive S1 CANSimple helper for ScooterMini
// Firmware: S1 0.6.11
// Node IDs: port / starboard follow the fleet profile
// ============================================================================

// ---------------------------------------------------------------------------
// Node IDs
// ---------------------------------------------------------------------------
#include "drive_addresses.h"
static constexpr uint8_t ODRV_AXIS_LEFT  = FleetDrive::port;
static constexpr uint8_t ODRV_AXIS_RIGHT = FleetDrive::starboard;

// ---------------------------------------------------------------------------
// CANSimple Command IDs (cmd_id)
// ---------------------------------------------------------------------------
enum ODriveCmd : uint8_t {
    ODRV_CMD_GET_VERSION             = 0x00,
    ODRV_CMD_HEARTBEAT               = 0x01,
    ODRV_CMD_ESTOP                   = 0x02,
    ODRV_CMD_GET_ERROR               = 0x03,
    ODRV_CMD_RxSDO                   = 0x04,
    ODRV_CMD_TxSDO                   = 0x05,
    ODRV_CMD_ADDRESS                 = 0x06,
    ODRV_CMD_SET_AXIS_STATE          = 0x07,
    ODRV_CMD_GET_ENCODER_ESTIMATES   = 0x09,
    ODRV_CMD_SET_CONTROLLER_MODE     = 0x0B,
    ODRV_CMD_SET_INPUT_POS           = 0x0C,
    ODRV_CMD_SET_INPUT_VEL           = 0x0D,
    ODRV_CMD_SET_INPUT_TORQUE        = 0x0E,
    ODRV_CMD_SET_LIMITS              = 0x0F,
    ODRV_CMD_SET_TRAJ_VEL_LIMIT      = 0x11,
    ODRV_CMD_GET_TEMPERATURE         = 0x15,
    ODRV_CMD_REBOOT                  = 0x16,
    ODRV_CMD_BUS_VI                  = 0x17,
    ODRV_CMD_CLEAR_ERRORS            = 0x18
};

// ---------------------------------------------------------------------------
// Axis States
// ---------------------------------------------------------------------------
enum ODriveAxisState : uint32_t {
    AXIS_STATE_UNDEFINED                  = 0,
    AXIS_STATE_IDLE                       = 1,
    AXIS_STATE_STARTUP_SEQUENCE           = 2,
    AXIS_STATE_FULL_CALIBRATION_SEQUENCE  = 3,
    AXIS_STATE_MOTOR_CALIBRATION          = 4,
    AXIS_STATE_ENCODER_OFFSET_CALIBRATION = 12,
    AXIS_STATE_ENCODER_INDEX_SEARCH       = 6,
    AXIS_STATE_CLOSED_LOOP_CONTROL        = 8,
    AXIS_STATE_LOCKIN_SPIN                = 9,
    AXIS_STATE_ENCODER_DIR_FIND           = 10,
    AXIS_STATE_HOMING                     = 11
};

// ---------------------------------------------------------------------------
// Telemetry (populated by odriveOnCanFrame())
// ---------------------------------------------------------------------------
extern uint32_t odriveLastCommandMs;

// Encoders
extern float encoderPos_L;
extern float encoderVel_L;
extern float encoderPos_R;
extern float encoderVel_R;

// Bus voltage / current
extern float busVoltage_L;
extern float busVoltage_R;
extern float busCurrent_L;
extern float busCurrent_R;

// Errors + states
extern uint32_t error_L;
extern uint32_t error_R;
extern uint8_t  state_L;
extern uint8_t  state_R;

extern uint32_t enc1_last_ms;
extern uint32_t enc1_prev_ms;
extern uint32_t enc1_period_ms;

extern uint32_t enc2_last_ms;
extern uint32_t enc2_prev_ms;
extern uint32_t enc2_period_ms;

extern bool enc1_valid;
extern bool enc2_valid;

extern bool enc_wd_armed_after_motion;
extern bool robotInAutoMode;


// ---------------------------------------------------------------------------
// Fast polling flag (AUTO mission precision mode)
// ---------------------------------------------------------------------------
extern bool odrv_fast_polling;
void odriveSetFastPolling(bool enable);

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------
void odriveInit(Adafruit_MCP2515 &can);
void odriveTask(Adafruit_MCP2515 &can);
void odriveSetVelocity(Adafruit_MCP2515 &can, float left, float right);
void odriveStop(Adafruit_MCP2515 &can);
// Caller explicitly selects Gonzo polarity; other callers keep legacy mapping.
void odriveOnCanFrame(uint16_t id, const uint8_t *data, uint8_t len, bool gonzoPolarity = false);
void odriveDebugPrintStatus();

void odriveDebugPrintEncoderTiming();
