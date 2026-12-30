#include <math.h>
#include <string.h>
#include "oled_manager.h"
#include "muppet_display.h"

// ================================================================
// Internal state
// ================================================================
static Adafruit_SSD1327 *oled = nullptr;

static uint32_t lastDrawMs = 0;
static constexpr uint32_t OLED_PERIOD_MS = 100;   // ~10 Hz UI

// Cached values to skip redundant redraws
static RobotMode lastMode        = RobotMode::BOOT;
static float     lastHeading_deg = 9999.f;
static float     lastRoll_deg    = 9999.f;
static float     lastPitch_deg   = 9999.f;
static int       lastRcPercent   = -1;
static float     lastVbat        = -1.f;
static bool      lastTiltWarn    = false;
static bool      lastTiltFault   = false;
static UiMode    lastUiMode      = (UiMode)255;
static uint8_t   lastMenuIndex   = 255;

static char lastMissionName[32]     = {0};
static char lastMenuMissionName[32] = {0};
static char lastAbortReason[32]      = {0};

// Heartbeat dot (cheap, no redraw)
static bool     hbDotOn      = false;
static uint32_t lastHbDotMs  = 0;
static constexpr uint32_t HB_DOT_PERIOD_MS = 500;

// ================================================================
// Init
// ================================================================
void oled_init(Adafruit_SSD1327 &d)
{
    oled = &d;

    lastMode        = RobotMode::BOOT;
    lastHeading_deg = 9999.f;
    lastRoll_deg    = 9999.f;
    lastPitch_deg   = 9999.f;
    lastRcPercent   = -1;
    lastVbat        = -1.f;
    lastTiltWarn    = false;
    lastTiltFault   = false;
    lastUiMode      = UI_NORMAL;
    lastMenuIndex   = 255;

    lastMissionName[0]     = '\0';
    lastMenuMissionName[0] = '\0';
    lastAbortReason[0]     = '\0';
}

// ================================================================
// Heartbeat dot (no full redraw)
// ================================================================
static void drawHeartbeatDot(bool enabled)
{
    if (!enabled || !oled) return;

    uint32_t now = millis();
    if (now - lastHbDotMs < HB_DOT_PERIOD_MS) return;

    lastHbDotMs = now;
    hbDotOn = !hbDotOn;

    // top-right corner
    const int x = 124;
    const int y = 4;
    const int r = 2;

    oled->fillCircle(x, y, r,
        hbDotOn ? SSD1327_WHITE : SSD1327_BLACK);

    oled->display();
}

// ================================================================
// Should we redraw?
// ================================================================
static bool needsRedraw(
    RobotMode   mode,
    const char *missionName,
    const char *abortReason,
    float       heading_deg,
    float       roll_deg,
    float       pitch_deg,
    int         rc_percent,
    float       vbat_volts,
    bool        tiltWarn,
    bool        tiltFault,
    UiMode      uiMode,
    uint8_t     menuIndex,
    const char *menuMissionName
)
{
    if (mode != lastMode) return true;
    if (fabsf(heading_deg - lastHeading_deg) > 0.3f) return true;
    if (fabsf(roll_deg    - lastRoll_deg)    > 0.2f) return true;
    if (fabsf(pitch_deg   - lastPitch_deg)   > 0.2f) return true;
    if (rc_percent != lastRcPercent) return true;
    if (fabsf(vbat_volts - lastVbat) > 0.05f) return true;

    if (tiltWarn  != lastTiltWarn)  return true;
    if (tiltFault != lastTiltFault) return true;

    if (uiMode    != lastUiMode)    return true;
    if (menuIndex != lastMenuIndex) return true;

    if (!missionName)     missionName     = "";
    if (!menuMissionName) menuMissionName = "";
    if (!abortReason)     abortReason     = "";

    if (strcmp(missionName,     lastMissionName)     != 0) return true;
    if (strcmp(menuMissionName, lastMenuMissionName) != 0) return true;
    if (strcmp(abortReason,     lastAbortReason)     != 0) return true;

    return false;
}

// ================================================================
// Update OLED
// ================================================================
void oled_update(
    RobotMode   mode,
    const char *missionName,
    const char *abortReason,
    float       heading_deg,
    float       roll_deg,
    float       pitch_deg,
    int         rc_percent,
    float       vbat_volts,
    bool        tiltWarn,
    bool        tiltFault,
    UiMode      uiMode,
    uint8_t     menuIndex,
    const char *menuMissionName
)
{
    if (!oled) return;

    uint32_t now = millis();
    if (now - lastDrawMs < OLED_PERIOD_MS) return;

    if (!missionName)     missionName     = "";
    if (!menuMissionName) menuMissionName = "";
    if (!abortReason)     abortReason     = "";

    if (!needsRedraw(
            mode, missionName, abortReason,
            heading_deg, roll_deg, pitch_deg,
            rc_percent, vbat_volts,
            tiltWarn, tiltFault,
            uiMode, menuIndex, menuMissionName))
    {
        if (uiMode != UI_AUTO_SUPPRESSED)
            drawHeartbeatDot(true);
        return;
    }

    lastDrawMs       = now;
    lastMode         = mode;
    lastHeading_deg  = heading_deg;
    lastRoll_deg     = roll_deg;
    lastPitch_deg    = pitch_deg;
    lastRcPercent    = rc_percent;
    lastVbat         = vbat_volts;
    lastTiltWarn     = tiltWarn;
    lastTiltFault    = tiltFault;
    lastUiMode       = uiMode;
    lastMenuIndex    = menuIndex;

    strncpy(lastMissionName, missionName, sizeof(lastMissionName)-1);
    strncpy(lastMenuMissionName, menuMissionName, sizeof(lastMenuMissionName)-1);
    strncpy(lastAbortReason, abortReason, sizeof(lastAbortReason)-1);

    lastMissionName[sizeof(lastMissionName)-1] = '\0';
    lastMenuMissionName[sizeof(lastMenuMissionName)-1] = '\0';
    lastAbortReason[sizeof(lastAbortReason)-1] = '\0';

    // ------------------------------------------------------------
    // AUTO SUPPRESSED
    // ------------------------------------------------------------
    if (uiMode == UI_AUTO_SUPPRESSED)
        return;

    oled->clearDisplay();
    oled->setTextColor(SSD1327_WHITE);

    // ------------------------------------------------------------
    // NORMAL HUD (Step 0.1)
    // ------------------------------------------------------------
    if (uiMode == UI_NORMAL)
    {
        oled->setTextSize(2);
        oled->setCursor(0, 0);
        if (mode == RobotMode::RC_SELECTED) oled->print(F("RC SEL"));
        else if (mode == RobotMode::RC) oled->print(F("RC ARM"));
        else oled->print(F("STBY"));

        oled->setTextSize(1);
        oled->setCursor(0, 24);
        oled->print(F("VBAT: "));
        oled->print(vbat_volts, 1);
        oled->print(F("V"));

        oled->display();
        drawHeartbeatDot(true);
        return;
    }

    if (uiMode == UI_SENDING_ARM) {
        oled->clearDisplay();

        oled->setTextSize(2);
        oled->setCursor(0, 0);
        oled->print(F("SENDING"));

        oled->setCursor(0, 18);
        oled->print(F("ARM"));

        oled->setTextSize(1);
        oled->setCursor(0, 45);
        oled->print(F("Mission: "));
        oled->print(menuMissionName);

        oled->setCursor(0, 60);
        oled->print(F("CAN 0x200 -> Node1"));

        oled->display();
        return;
    }

    // ------------------------------------------------------------
    // MISSION SELECT
    // ------------------------------------------------------------
    if (uiMode == UI_MENU_MISSION)
    {
        oled->setTextSize(2);
        oled->setCursor(0, 0);
        oled->print(F("Mission"));

        oled->setTextSize(1);
        oled->setCursor(0, 26);
        oled->print(F("Rotate, press to arm"));

        oled->setTextSize(2);
        oled->setCursor(0, 52);
        oled->print(menuMissionName);

        oled->display();
        drawHeartbeatDot(true);
        return;
    }

    // ------------------------------------------------------------
    // CONFIRM ARM
    // ------------------------------------------------------------
    if (uiMode == UI_CONFIRM_ARM)
    {
        oled->setTextSize(2);
        oled->setCursor(0, 0);
        oled->print(F("ARM?"));

        oled->setTextSize(1);
        oled->setCursor(0, 26);
        oled->print(F("Press to START"));

        oled->setTextSize(2);
        oled->setCursor(0, 52);
        oled->print(menuMissionName);

        oled->display();
        drawHeartbeatDot(true);
        return;
    }

    // ------------------------------------------------------------
    // ABORT
    // ------------------------------------------------------------
    if (uiMode == UI_ABORT_SCREEN)
    {
        oled->setTextSize(2);
        oled->setCursor(0, 0);
        oled->print(F("ABORT"));

        oled->setTextSize(1);
        oled->setCursor(0, 26);
        oled->print(abortReason[0] ? abortReason : "UNKNOWN");

        oled->setCursor(0, 44);
        oled->print(F("Long press reset"));

        oled->display();
        return;
    }
}