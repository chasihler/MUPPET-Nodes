#include <Arduino.h>
#include <Adafruit_MCP2515.h>
#include "muppet_can.h"
#include "muppet_can_ids.h"
#include "odrive.h"
#include "drive_polarity.h"
#include "muppet_core.h"


// -----------------------------------------------------------------------------
//  ODrive CAN layout (S1 style)
// -----------------------------------------------------------------------------

// Note: scooter_main defines the globals for encoder position / velocity
// and vbat. We only declare extern references here.

// ============================================================================
// Telemetry variables (match externs in odrive.h)
// ============================================================================

bool DBG_ENCODERS2 = true;
uint32_t odriveLastCommandMs = 0;

float encoderPos_L = 0.0f;
float encoderVel_L = 0.0f;
float encoderPos_R = 0.0f;
float encoderVel_R = 0.0f;

float busVoltage_L = 0.0f;
float busVoltage_R = 0.0f;
float busCurrent_L = 0.0f;
float busCurrent_R = 0.0f;

// ============================================================================
// Encoder message timing diagnostics
// ============================================================================

uint32_t enc1_last_ms       = 0;
uint32_t enc1_prev_ms       = 0;
uint32_t enc1_period_ms     = 0;

uint32_t enc2_last_ms       = 0;
uint32_t enc2_prev_ms       = 0;
uint32_t enc2_period_ms     = 0;

bool enc1_valid = false;
bool enc2_valid = false;

// -----------------------------------------------------------------------------
//  Debug flag
// -----------------------------------------------------------------------------
static const bool ODRIVE_DEBUG = false;

// -----------------------------------------------------------------------------
//  Internal state for init sequence
// -----------------------------------------------------------------------------
enum OdriveInitState : uint8_t {
    ODRV_INIT_IDLE = 0,
    ODRV_INIT_REQ_BUS_VI,
    ODRV_INIT_WAIT_BUS_VI,
    ODRV_INIT_SET_AXIS_STATES,
    ODRV_INIT_DONE
};

static OdriveInitState g_initState = ODRV_INIT_IDLE;
static uint32_t        g_initStartMs = 0;

// Used to avoid spamming BUS_VI request
static bool g_busViRequested = false;

// Optional "fast polling" hint from the main controller
bool odrv_fast_polling = false;

// -----------------------------------------------------------------------------
//  Helpers: ID construction
// -----------------------------------------------------------------------------
static inline uint16_t odriveMakeId(uint8_t axis, uint16_t cmd)
{
    // S1 format: (axis_id << 5) | cmd_id
    return (uint16_t)(((uint16_t)axis << 5) | (cmd & 0x1F));
}

// -----------------------------------------------------------------------------
//  Low-level CAN TX helpers for ODrive
// -----------------------------------------------------------------------------
static void txFloat2(Adafruit_MCP2515 &can, uint16_t id, float a, float b)
{
    union {
        float    f;
        uint8_t  b[4];
    } u;

    if (!can.beginPacket(id)) {
        if (ODRIVE_DEBUG) {
            Serial.println(F("[ODRIVE] WARN: beginPacket failed"));
        }
        return;
    }

    u.f = a;
    can.write(u.b[0]); can.write(u.b[1]); can.write(u.b[2]); can.write(u.b[3]);

    u.f = b;
    can.write(u.b[0]); can.write(u.b[1]); can.write(u.b[2]); can.write(u.b[3]);

    can.endPacket();
}

static void txU32(Adafruit_MCP2515 &can, uint16_t id, uint32_t v)
{
    if (!can.beginPacket(id)) {
        if (ODRIVE_DEBUG) {
            Serial.println(F("[ODRIVE] WARN: beginPacket failed (U32)"));
        }
        return;
    }

    can.write((uint8_t)(v & 0xFF));
    can.write((uint8_t)((v >> 8)  & 0xFF));
    can.write((uint8_t)((v >> 16) & 0xFF));
    can.write((uint8_t)((v >> 24) & 0xFF));

    can.endPacket();
}

// -----------------------------------------------------------------------------
//  Public API
// -----------------------------------------------------------------------------

void odriveDebugPrintEncoderTiming() {
    static uint32_t lastPrint = 0;
    uint32_t now = millis();
    if (!DBG_ENCODERS2) return;
    if (now - lastPrint < 500) return;   // every 500ms
    lastPrint = now;

    float freq1 = (enc1_period_ms > 0) ? (1000.0f / enc1_period_ms) : 0.0f;
    float freq2 = (enc2_period_ms > 0) ? (1000.0f / enc2_period_ms) : 0.0f;

    Serial.print(F("[ENC RATE] A1: "));
    Serial.print(enc1_period_ms);
    Serial.print(F(" ms ("));
    Serial.print(freq1, 1);
    Serial.print(F(" Hz)  |  A2: "));
    Serial.print(enc2_period_ms);
    Serial.print(F(" ms ("));
    Serial.print(freq2, 1);
    Serial.println(F(" Hz)"));
}


void odriveInit(Adafruit_MCP2515 &can)
{
    (void)can;
    g_initState   = ODRV_INIT_REQ_BUS_VI;
    g_initStartMs = millis();
    g_busViRequested = false;

    if (ODRIVE_DEBUG) {
        Serial.println(F("[ODRIVE] Init requested"));
    }
}

// Velocity setpoint in rev/s (S1 default units)
void odriveSetVelocity(Adafruit_MCP2515 &can, float left, float right)
{
    // Axis mapping: LEFT / RIGHT
    txFloat2(can,
             odriveMakeId(ODRV_AXIS_LEFT, ODRV_CMD_SET_INPUT_VEL),
             left,
             0.0f);
    txFloat2(can,
             odriveMakeId(ODRV_AXIS_RIGHT, ODRV_CMD_SET_INPUT_VEL),
             right,
             0.0f);

    // Any non-zero velocity should count as motion
    if (fabsf(left) > 0.00001f || fabsf(right) > 0.00001f)
    {
        odriveLastCommandMs = millis();
        enc_wd_armed_after_motion = true;
    }


}

void odriveStop(Adafruit_MCP2515 &can)
{
    odriveSetVelocity(can, 0.0f, 0.0f);
}

// Optional fast-polling hint from Node1 (AUTO mission drive-distance)
void odriveSetFastPolling(bool enable)
{
    odrv_fast_polling = enable;
}

// -----------------------------------------------------------------------------
//  One-shot BUS_VI request (used during init)
// -----------------------------------------------------------------------------
static void odriveRequestBusViOnce(Adafruit_MCP2515 &can)
{
    if (g_busViRequested) return;

    uint16_t id = odriveMakeId(ODRV_AXIS_RIGHT, ODRV_CMD_BUS_VI);  // use one axis
    if (can.beginPacket(id, 1, false)) {
        can.write((uint8_t)0x01);  // dummy payload
        can.endPacket();

        g_busViRequested = true;

        if (ODRIVE_DEBUG) {
            Serial.println(F("[ODRIVE] BUS_VI one-shot request → RIGHT axis"));
        }
    } else {
        if (ODRIVE_DEBUG) {
            Serial.println(F("[ODRIVE] WARN: BUS_VI beginPacket failed"));
        }
    }
}

// -----------------------------------------------------------------------------
//  Initialization state machine
// -----------------------------------------------------------------------------
static void odriveInitSequence(Adafruit_MCP2515 &can)
{
    uint32_t now = millis();

    switch (g_initState)
    {
        case ODRV_INIT_IDLE:
            // Init not requested yet
            break;

        case ODRV_INIT_REQ_BUS_VI:
            odriveRequestBusViOnce(can);
            g_initState = ODRV_INIT_WAIT_BUS_VI;
            g_initStartMs = now;
            if (ODRIVE_DEBUG) {
                Serial.println(F("[ODRIVE] INIT: waiting for BUS_VI..."));
            }
            break;

        case ODRV_INIT_WAIT_BUS_VI:
            // We just wait here until odriveOnCanFrame() sees BUS_VI and
            // we decide it's acceptable, or we timeout and continue anyway.
            if (now - g_initStartMs > 1000) {
                // Timeout → proceed
                g_initState = ODRV_INIT_SET_AXIS_STATES;
                if (ODRIVE_DEBUG) {
                    Serial.println(F("[ODRIVE] INIT: BUS_VI timeout, continuing"));
                }
            }
            break;

        case ODRV_INIT_SET_AXIS_STATES:
        {
            // Put both axes into CLOSED_LOOP_CONTROL
            uint32_t state = AXIS_STATE_CLOSED_LOOP_CONTROL;

            txU32(can,
                  odriveMakeId(ODRV_AXIS_LEFT, ODRV_CMD_SET_AXIS_STATE),
                  state);
            txU32(can,
                  odriveMakeId(ODRV_AXIS_RIGHT, ODRV_CMD_SET_AXIS_STATE),
                  state);

            g_initState = ODRV_INIT_DONE;
            if (ODRIVE_DEBUG) {
                Serial.println(F("[ODRIVE] INIT: requested CLOSED_LOOP_CONTROL"));
            }
            break;
        }

        case ODRV_INIT_DONE:
        default:
            // Nothing to do
            break;
    }
}

// -----------------------------------------------------------------------------
//  Background ODrive work
//  - Called regularly from loop() by Node1
// -----------------------------------------------------------------------------

// -----------------------------------------------------------------------------
//  Background ODrive work (Option A: Idle Polling + Moving Polling + Fast Polling)
//  - Alternating L/R encoder requests preserved
// -----------------------------------------------------------------------------
void odriveTask(Adafruit_MCP2515 &can)
{
    // Handle initialization state machine first
    odriveInitSequence(can);

    uint32_t now = millis();

    // ---------------------------------------------------------
    // Determine movement state
    // ---------------------------------------------------------
    const uint32_t MOVE_TIMEOUT_MS = 300;
    bool robotMoving = ((now - odriveLastCommandMs) < MOVE_TIMEOUT_MS);

    // ---------------------------------------------------------
    // Select polling period based on mode
    // ---------------------------------------------------------
    static uint32_t lastPollMs = 0;

    uint32_t pollPeriod = 0;

    if (robotInAutoMode) {
        // IN AUTO MODE WE ALWAYS POLL — even if robot is idle
        if (odrv_fast_polling) {
            pollPeriod = 20;       // 50 Hz when near target
        } else if (robotMoving) {
            pollPeriod = 50;       // 20 Hz normal drive
        } else {
            pollPeriod = 100;      // 10 Hz idle AUTO polling  (keeps WD fed)
        }
    }
    else {
        // Not AUTO — only poll when motors actually commanded
        if (!robotMoving) return;  // RC/Manual idle → no CAN load
        pollPeriod = 50;           // 20 Hz while moving in RC
    }

    // ---------------------------------------------------------
    // Throttle polls to selected rate
    // ---------------------------------------------------------
    if (now - lastPollMs < pollPeriod)
        return;

    lastPollMs = now;

    // ---------------------------------------------------------
    // Alternating polling (your original request preserved)
    // ---------------------------------------------------------
    static bool pollLeftThisCycle = true;

    uint16_t idL = odriveMakeId(ODRV_AXIS_LEFT,  ODRV_CMD_GET_ENCODER_ESTIMATES);
    uint16_t idR = odriveMakeId(ODRV_AXIS_RIGHT, ODRV_CMD_GET_ENCODER_ESTIMATES);

    if (pollLeftThisCycle) {
        if (can.beginPacket(idL, 0, true))
            can.endPacket();
    } else {
        if (can.beginPacket(idR, 0, true))
            can.endPacket();
    }

    pollLeftThisCycle = !pollLeftThisCycle;  // flip for next cycle
}


// -----------------------------------------------------------------------------
//  RX handler: decode ODrive CAN frames
// -----------------------------------------------------------------------------
void odriveOnCanFrame(uint16_t id, const uint8_t *data, uint8_t len, bool gonzoPolarity)
{
    // Extract axis and cmd from S1 ID layout
    uint8_t  node_id = (uint8_t)(id >> 5);
    uint16_t cmd     = (uint16_t)(id & 0x1F);

    if (ODRIVE_DEBUG) {
        // You can add filtered debug prints here if desired
    }

    // ----------------------------------------------------------
    // BUS_VI: bus voltage & current (per axis)
    // ----------------------------------------------------------
    if (cmd == ODRV_CMD_BUS_VI && len == 8) {
        union {
            float    f;
            uint8_t  b[4];
        } u;

        // Voltage
        u.b[0] = data[0]; u.b[1] = data[1];
        u.b[2] = data[2]; u.b[3] = data[3];
        float v = u.f;

        // Current
        u.b[0] = data[4]; u.b[1] = data[5];
        u.b[2] = data[6]; u.b[3] = data[7];
        float i = u.f;

        if (node_id == ODRV_AXIS_LEFT) {
            busVoltage_L = v;
            busCurrent_L = i;
        } else if (node_id == ODRV_AXIS_RIGHT) {
            busVoltage_R = v;
            busCurrent_R = i;
        }
/*
        // Main VBAT estimate: average of both (if populated)
        if (busVoltage_L > 1.0f && busVoltage_R > 1.0f) {
            vbat_volts = 0.5f * (busVoltage_L + busVoltage_R);
        } else if (busVoltage_L > 1.0f) {
            vbat_volts = busVoltage_L;
        } else if (busVoltage_R > 1.0f) {
            vbat_volts = busVoltage_R;
        }
*/
        if (ODRIVE_DEBUG) {
            Serial.print(F("[ODRIVE] BUS_VI axis="));
            Serial.print(node_id);
            Serial.print(F(" V="));
            Serial.print(v, 2);
            Serial.print(F(" I="));
            Serial.println(i, 2);
        }

        return;
    }

    // ----------------------------------------------------------
    // GET_ENCODER_ESTIMATES: position & velocity
    // ----------------------------------------------------------
// ----------------------------------------------------------
// GET_ENCODER_ESTIMATES: position & velocity
// ----------------------------------------------------------
if (cmd == ODRV_CMD_GET_ENCODER_ESTIMATES && len == 8) {
    union {
        float    f;
        uint8_t  b[4];
    } u;

    // Decode Position (rev)
    u.b[0] = data[0]; u.b[1] = data[1];
    u.b[2] = data[2]; u.b[3] = data[3];
    float pos = u.f;

    // Decode Velocity (rev/s)
    u.b[0] = data[4]; u.b[1] = data[5];
    u.b[2] = data[6]; u.b[3] = data[7];
    float vel = u.f;

    uint32_t now = millis();

    // -------------------------------------
    // LEFT AXIS
    // -------------------------------------
    if (node_id == ODRV_AXIS_LEFT) {
        encoderPos_L = DrivePolarity::rawToForward(pos, false, gonzoPolarity);
        encoderVel_L = DrivePolarity::rawToForward(vel, false, gonzoPolarity);

        // Update timing diagnostics
        enc1_prev_ms   = enc1_last_ms;
        enc1_last_ms   = now;
        if (enc1_prev_ms != 0)
            enc1_period_ms = enc1_last_ms - enc1_prev_ms;

        enc1_valid = true;   // <--- NEW

        if (DBG_ENCODERS2) {
            // Optional fast debug
            //Serial.println("[ODRV] LEFT enc frame");
        }
    }

    // -------------------------------------
    // RIGHT AXIS
    // -------------------------------------
    else if (node_id == ODRV_AXIS_RIGHT) {
        // Normalize both wheels to chassis-forward, not raw motor direction.
        encoderPos_R = DrivePolarity::rawToForward(pos, true, gonzoPolarity);
        encoderVel_R = DrivePolarity::rawToForward(vel, true, gonzoPolarity);

        enc2_prev_ms   = enc2_last_ms;
        enc2_last_ms   = now;
        if (enc2_prev_ms != 0)
            enc2_period_ms = enc2_last_ms - enc2_prev_ms;

        enc2_valid = true;   // <--- NEW
        if (DBG_ENCODERS2) {
            // Optional fast debug
            //Serial.println("[ODRV] RIGHT enc frame");
        }
    }

    return;
}
    // ----------------------------------------------------------
    // HEARTBEAT / ERROR / OTHER (optional to decode)
    // ----------------------------------------------------------
    // You can expand this with heartbeat or error decoding if needed.
}
