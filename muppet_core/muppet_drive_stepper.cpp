#include "muppet_drive_stepper.h"
#include <Wire.h>
#include <Tic.h>

/*
 *  MUPPET Stepper Drive Backend
 *  ----------------------------
 *  Differential drive using Pololu Tic I2C stepper controllers
 *
 *  UPDATE POLICY (IMPORTANT):
 *    - Hardware is updated immediately on command change
 *    - Otherwise refreshed at 5 Hz to satisfy Tic watchdog
 *    - Current limit commands are ONLY sent when they change
 *
 *  This avoids redundant I2C traffic while preserving safety.
 */

// ============================
// Configuration (robot-specific)
// ============================

static constexpr uint8_t TIC_PORT_ADDR      = 14;
static constexpr uint8_t TIC_STARBOARD_ADDR = 15;

// ------------------------------------------------------------
// Stepper + Tic scaling
// ------------------------------------------------------------

static constexpr int32_t STEPPER_STEPS_PER_REV  = 200;
static constexpr int32_t STEPPER_MICROSTEP      = 16;
static constexpr int32_t STEPPER_PULSES_PER_REV =
    STEPPER_STEPS_PER_REV * STEPPER_MICROSTEP;

static constexpr int32_t TIC_TIMEBASE = 10000;
static constexpr int32_t MOTOR_MULTI  =
    STEPPER_PULSES_PER_REV * TIC_TIMEBASE;

// Motion profile
static constexpr uint32_t DEFAULT_MAX_ACCEL = 150000;
static constexpr uint32_t DEFAULT_MAX_DECEL = 320000;

// Current limits (mA)
static constexpr uint16_t CURRENT_MOVING    = 2000;
static constexpr uint16_t CURRENT_LOW_SPEED = 750;
static constexpr uint16_t CURRENT_STOPPED   = 0;

// Steering behavior
static constexpr int MIN_TURN_SPEED = 150;

// Keepalive rate (≥ Tic watchdog requirement)
static constexpr uint32_t STEPPER_KEEPALIVE_MS = 200; // 5 Hz

// ------------------------------------------------------------
// Physical motor inversion (DOCUMENTED HARDWARE TRUTH)
// ------------------------------------------------------------

//static constexpr bool STEPPER_FORWARD_INVERTED = true;
static constexpr bool PORT_INVERTED            = false;
static constexpr bool STARBOARD_INVERTED       = false;

// ============================
// Internal helpers
// ============================

static float steering_offset(float turn, float rate, bool port)
{
    float speed = rate;

    if (rate != 0.0f)
    {
        float m = turn / 100.0f;
        float d = fabs(rate) * m * 0.7f;

        if (turn > 0)
            speed = port ? rate - d : rate + d;
        else if (turn < 0)
            speed = port ? rate + d : rate - d;
    }
    else
    {
        if (turn > 0)
            speed = port ? -0.10f : 0.10f;
        else if (turn < 0)
            speed = port ?  0.10f : -0.10f;
    }

    return speed;
}

// ============================
// Class implementation
// ============================

MuppetStepperDrive::MuppetStepperDrive() :
    tic_port(TIC_PORT_ADDR),
    tic_starboard(TIC_STARBOARD_ADDR)
{
}

void MuppetStepperDrive::begin()
{
    Wire.begin();

    static constexpr uint32_t TIC_MAX_SPEED = 120000000;

    tic_port.setMaxSpeed(TIC_MAX_SPEED);
    tic_starboard.setMaxSpeed(TIC_MAX_SPEED);

    tic_port.setMaxAccel(DEFAULT_MAX_ACCEL);
    tic_starboard.setMaxAccel(DEFAULT_MAX_ACCEL);

    tic_port.setMaxDecel(DEFAULT_MAX_DECEL);
    tic_starboard.setMaxDecel(DEFAULT_MAX_DECEL);

    disable();
}

void MuppetStepperDrive::enable()
{
    if (enabled) return;

    tic_port.exitSafeStart();
    tic_starboard.exitSafeStart();

    tic_port.energize();
    tic_starboard.energize();

    enabled = true;
    dirty   = true;
}

void MuppetStepperDrive::disable()
{
    tic_port.setTargetVelocity(0);
    tic_starboard.setTargetVelocity(0);

    tic_port.setCurrentLimit(CURRENT_STOPPED);
    tic_starboard.setCurrentLimit(CURRENT_STOPPED);

    tic_port.deenergize();
    tic_starboard.deenergize();

    enabled = false;
}

void MuppetStepperDrive::update(const DriveCommand& cmd)
{
    if (cmd.emergency_stop || !cmd.enable)
    {
        disable();
        return;
    }

    if (!enabled)
        enable();

    if (cmd.velocity != state.velocity ||
        cmd.turn     != state.turn)
    {
        state.velocity = cmd.velocity;
        state.turn     = cmd.turn;
        dirty = true;
    }
}

void MuppetStepperDrive::tick(uint32_t now_ms)
{
    if (!enabled)
    {
        resetWatchdog();
        return;
    }

    const bool setpoint_changed =
        dirty ||
        state.velocity != last_sent_vel ||
        state.turn     != last_sent_turn;

    const bool keepalive_due =
        (now_ms - last_send_ms) >= STEPPER_KEEPALIVE_MS;

    if (!setpoint_changed && !keepalive_due)
    {
        resetWatchdog();
        return;
    }

    // ----------------------------------------------------------
    // Compute wheel velocities
    // ----------------------------------------------------------
    float port_rev_s =
        steering_offset(state.turn, state.velocity, true);
    float starboard_rev_s =
        steering_offset(state.turn, state.velocity, false);

    if (PORT_INVERTED)      port_rev_s      = -port_rev_s;
    if (STARBOARD_INVERTED) starboard_rev_s = -starboard_rev_s;

    int32_t port_cmd      = (int32_t)(port_rev_s      * MOTOR_MULTI);
    int32_t starboard_cmd = (int32_t)(starboard_rev_s * MOTOR_MULTI);


    // ----------------------------------------------------------
    // Current limiting (ONLY if changed)
    // ----------------------------------------------------------
    uint16_t port_curr =
        abs(port_cmd) < MIN_TURN_SPEED ? CURRENT_LOW_SPEED : CURRENT_MOVING;
    uint16_t star_curr =
        abs(starboard_cmd) < MIN_TURN_SPEED ? CURRENT_LOW_SPEED : CURRENT_MOVING;

    if (port_curr != last_curr_port)
    {
        tic_port.setCurrentLimit(port_curr);
        last_curr_port = port_curr;
    }

    if (star_curr != last_curr_star)
    {
        tic_starboard.setCurrentLimit(star_curr);
        last_curr_star = star_curr;
    }

    // ----------------------------------------------------------
    // Velocity commands (change OR keepalive)
    // ----------------------------------------------------------
    tic_port.setTargetVelocity(port_cmd);
    tic_starboard.setTargetVelocity(starboard_cmd);

    last_sent_vel  = state.velocity;
    last_sent_turn = state.turn;
    last_send_ms   = now_ms;
    dirty          = false;

    resetWatchdog();
}

void MuppetStepperDrive::forceDirty()
{
    dirty = true;
}

void MuppetStepperDrive::resetWatchdog()
{
    tic_port.resetCommandTimeout();
    tic_starboard.resetCommandTimeout();
}

// ============================
// Telemetry / status
// ============================

int32_t MuppetStepperDrive::getOdoPort()
{
    return tic_port.getCurrentPosition();
}

int32_t MuppetStepperDrive::getOdoStarboard()
{
    return tic_starboard.getCurrentPosition();
}

bool MuppetStepperDrive::hasFault()
{
    return (tic_port.getErrorStatus() | tic_starboard.getErrorStatus()) != 0;
}

uint16_t MuppetStepperDrive::getBusVoltage()
{
    return tic_port.getVinVoltage();
}