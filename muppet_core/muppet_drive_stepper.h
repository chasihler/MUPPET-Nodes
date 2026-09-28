#pragma once

#include <Arduino.h>
#include <Tic.h>

struct DriveCommand
{
    bool    enable;
    bool    emergency_stop;
    int16_t velocity;   // rev/s (scaled upstream)
    int16_t turn;       // steering intent
};

class MuppetStepperDrive
{
public:
    MuppetStepperDrive();

    void begin();
    void enable();
    void disable();

    // Declarative: records desired state only
    void update(const DriveCommand& cmd);

    // Imperative: pushes state to hardware (rate-limited)
    void tick(uint32_t now_ms);

    void forceDirty();

    int32_t  getOdoPort();
    int32_t  getOdoStarboard();
    bool     hasFault();
    uint16_t getBusVoltage();

private:
    void resetWatchdog();

private:
    TicI2C tic_port;
    TicI2C tic_starboard;

    struct
    {
        int16_t velocity = 0;
        int16_t turn     = 0;
    } state;

    bool enabled = false;
    bool dirty   = false;

    // --- Rate limiting / liveness ---
    uint32_t last_send_ms = 0;

    // --- Last applied setpoints ---
    int16_t last_sent_vel  = INT16_MIN;
    int16_t last_sent_turn = INT16_MIN;

    // --- Current limit tracking ---
    uint16_t last_curr_port  = 0;
    uint16_t last_curr_star  = 0;
};