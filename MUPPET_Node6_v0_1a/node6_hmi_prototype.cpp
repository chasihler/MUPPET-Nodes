#include <cmath>
#include <cstdint>

#include "hardware/clocks.h"
#include "lvgl.h"
#include "pico/stdlib.h"

#include "bsp_i2c.h"
#include "bsp_xl2515.h"
#include "lv_port_disp.h"
#include "lv_port_indev.h"
#include "muppet_can_ids.h"
#include "muppet_types.h"

namespace {

constexpr uint32_t kLvglTickMs = 10;
constexpr uint32_t kNode1TimeoutMs = 1500;
constexpr uint32_t kTelemetryTimeoutMs = 3000;
constexpr uint32_t kCanTrafficTimeoutMs = 1200;
constexpr uint32_t kDashboardRefreshMs = 250;
constexpr uint32_t kPressFeedbackMs = 60;

constexpr uint32_t kBlack = 0x000000;
constexpr uint32_t kWhite = 0xF2F4EF;
constexpr uint32_t kMuted = 0xA1AAA5;
constexpr uint32_t kRule = 0x39433D;
constexpr uint32_t kLime = 0xB6E647;
constexpr uint32_t kRed = 0xD62F3A;
constexpr uint32_t kGreen = 0x39755F;
constexpr uint32_t kDim = 0x252A27;

enum class UiPage : uint8_t {
    Splash,
    Status,
    Menu,
    MissionConfirm,
    ClearConfirm
};

UiPage currentPage = UiPage::Splash;
bool redrawRequested = true;
lv_obj_t* root = nullptr;
lv_obj_t* modeValueLabel = nullptr;
lv_obj_t* missionValueLabel = nullptr;
lv_obj_t* nodeValueLabel = nullptr;
lv_obj_t* faultValueLabel = nullptr;
lv_obj_t* confirmStateLabel = nullptr;
lv_obj_t* touchValueLabel = nullptr;
lv_obj_t* statusBarModeLabel = nullptr;
lv_obj_t* statusBarBatteryLabel = nullptr;
lv_obj_t* statusBarBatteryIcon = nullptr;
lv_obj_t* heartCanvas = nullptr;
lv_obj_t* splashMenuButton = nullptr;
lv_obj_t* splashMenuLabel = nullptr;
static lv_color_t heartBuffer[24 * 24];

RobotMode robotMode = RobotMode::BOOT;
bool modeReceived = false;
uint32_t lastModeMs = 0;
uint32_t lastNode1HeartbeatMs = 0;
uint32_t lastCanTrafficMs = 0;
bool batteryReceived = false;
float batteryVolts = 0.0f;
uint32_t lastBatteryMs = 0;
bool faultsReceived = false;
uint8_t lastFaultBits = 0;
MissionID currentMission = MISSION_NONE;
MissionID selectedMission = MISSION_NONE;
bool selectedMissionAcknowledged = false;
bool touchDetected = false;
bool splashLaunchPending = false;
uint32_t splashLaunchAtMs = 0;
uint32_t lastDashboardRefreshMs = 0;

void set_cpu_clock(uint32_t frequency_mhz) {
    set_sys_clock_khz(frequency_mhz * 1000, true);
    clock_configure(clk_peri,
                    0,
                    CLOCKS_CLK_PERI_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS,
                    frequency_mhz * 1000000,
                    frequency_mhz * 1000000);
}

bool lvgl_tick_callback(struct repeating_timer*) {
    lv_tick_inc(kLvglTickMs);
    return true;
}

bool node1_online(uint32_t now_ms) {
    return lastNode1HeartbeatMs != 0 && now_ms - lastNode1HeartbeatMs < kNode1TimeoutMs;
}

bool mode_is_fresh_standby(uint32_t now_ms) {
    return modeReceived && node1_online(now_ms) &&
           now_ms - lastModeMs < kNode1TimeoutMs && robotMode == RobotMode::STBY;
}

const char* mode_name() {
    switch (robotMode) {
    case RobotMode::BOOT: return "BOOT";
    case RobotMode::STBY: return "STANDBY";
    case RobotMode::WAIT: return "WAIT";
    case RobotMode::RC: return "RC (PI CONTROL)";
    case RobotMode::AUTO: return "AUTONOMOUS";
    case RobotMode::FAULT: return "FAULT";
    case RobotMode::ESTOP: return "E-STOP";
    }
    return "UNKNOWN";
}

const char* mission_name(MissionID mission) {
    switch (mission) {
    case MISSION_SBC1: return "SBC #1";
    case MISSION_SBC2: return "SBC #2";
    case MISSION_SBC3: return "SBC #3";
    case MISSION_PCC: return "POP CAN";
    case MISSION_TEST: return "TEST";
    case MISSION_MAGELLAN: return "MAGELLAN";
    case MISSION_NONE:
    case MISSION_COUNT:
        return "NO TASK SELECTED";
    }
    return "UNKNOWN TASK";
}

lv_obj_t* add_label(lv_obj_t* parent,
                    const char* text,
                    const lv_font_t* font,
                    uint32_t color,
                    lv_coord_t x,
                    lv_coord_t y) {
    lv_obj_t* label = lv_label_create(parent);
    lv_label_set_text(label, text);
    lv_obj_set_style_text_font(label, font, 0);
    lv_obj_set_style_text_color(label, lv_color_hex(color), 0);
    lv_obj_set_pos(label, x, y);
    return label;
}

void add_rule(lv_obj_t* parent, lv_coord_t x, lv_coord_t y, lv_coord_t width) {
    lv_obj_t* rule = lv_obj_create(parent);
    lv_obj_remove_style_all(rule);
    lv_obj_set_size(rule, width, 2);
    lv_obj_set_pos(rule, x, y);
    lv_obj_set_style_bg_color(rule, lv_color_hex(kRule), 0);
    lv_obj_set_style_bg_opa(rule, LV_OPA_COVER, 0);
}

void add_frame(lv_obj_t* parent) {
    lv_obj_t* frame = lv_obj_create(parent);
    lv_obj_remove_style_all(frame);
    lv_obj_set_size(frame, 760, 440);
    lv_obj_set_pos(frame, 20, 20);
    lv_obj_set_style_bg_opa(frame, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(frame, 2, 0);
    lv_obj_set_style_border_color(frame, lv_color_hex(kLime), 0);
    lv_obj_set_style_radius(frame, 8, 0);
    lv_obj_clear_flag(frame, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
}

void draw_heart(bool traffic_recent) {
    if (heartCanvas == nullptr) {
        return;
    }

    static const lv_point_t points[] = {
        {12, 22}, {3, 14}, {1, 12}, {0, 9}, {0, 6}, {2, 3},
        {5, 1}, {8, 1}, {12, 5}, {16, 1}, {19, 1}, {22, 3},
        {23, 6}, {23, 9}, {22, 12}, {12, 22}
    };
    lv_canvas_fill_bg(heartCanvas, lv_color_hex(kBlack), LV_OPA_COVER);

    if (traffic_recent) {
        lv_draw_rect_dsc_t fill;
        lv_draw_rect_dsc_init(&fill);
        fill.bg_color = lv_color_hex(kLime);
        fill.bg_opa = LV_OPA_COVER;
        fill.border_width = 0;
        lv_canvas_draw_polygon(heartCanvas, points, sizeof(points) / sizeof(points[0]), &fill);
    } else {
        lv_draw_line_dsc_t outline;
        lv_draw_line_dsc_init(&outline);
        outline.color = lv_color_hex(kMuted);
        outline.width = 2;
        outline.opa = LV_OPA_COVER;
        lv_canvas_draw_line(heartCanvas, points, sizeof(points) / sizeof(points[0]), &outline);
    }
    lv_obj_invalidate(heartCanvas);
}

void set_page(UiPage page) {
    currentPage = page;
    redrawRequested = true;
}

void launch_splash_menu() {
    if (currentPage != UiPage::Splash || splashLaunchPending) {
        return;
    }

    touchDetected = true;
    splashLaunchPending = true;
    splashLaunchAtMs = to_ms_since_boot(get_absolute_time()) + kPressFeedbackMs;
    if (splashMenuButton != nullptr && splashMenuLabel != nullptr) {
        lv_obj_set_style_bg_color(splashMenuButton, lv_color_hex(kLime), 0);
        lv_obj_set_style_text_color(splashMenuLabel, lv_color_hex(kBlack), 0);
    }
}

void on_splash_tap(lv_event_t*) {
    launch_splash_menu();
}

void on_open_menu(lv_event_t*) {
    set_page(UiPage::Menu);
}

void on_back_to_status(lv_event_t*) {
    set_page(UiPage::Status);
}

void on_back_to_menu(lv_event_t*) {
    set_page(UiPage::Menu);
}

void on_estop(lv_event_t*) {
    uint8_t no_payload = 0;
    bsp_xl2515_send(CAN_ESTOP_COMMAND, &no_payload, 0);
    set_page(UiPage::Status);
}

void on_clear_request(lv_event_t*) {
    set_page(UiPage::ClearConfirm);
}

void on_clear_confirm(lv_event_t*) {
    const uint32_t now_ms = to_ms_since_boot(get_absolute_time());
    if (modeReceived && node1_online(now_ms) &&
        now_ms - lastModeMs < kNode1TimeoutMs && robotMode == RobotMode::ESTOP) {
        uint8_t no_payload = 0;
        bsp_xl2515_send(CAN_ESTOP_CLEAR, &no_payload, 0);
    }
    set_page(UiPage::Status);
}

void on_select_mission(lv_event_t* event) {
    const uintptr_t raw_mission = reinterpret_cast<uintptr_t>(lv_event_get_user_data(event));
    if (raw_mission <= MISSION_NONE || raw_mission >= MISSION_COUNT) {
        return;
    }

    selectedMission = static_cast<MissionID>(raw_mission);
    selectedMissionAcknowledged = false;
    const uint8_t payload = static_cast<uint8_t>(selectedMission);
    bsp_xl2515_send(CAN_MISSION_SELECT, const_cast<uint8_t*>(&payload), 1);
    set_page(UiPage::MissionConfirm);
}

void on_mission_start(lv_event_t*) {
    const uint32_t now_ms = to_ms_since_boot(get_absolute_time());
    if (!selectedMissionAcknowledged || !mode_is_fresh_standby(now_ms)) {
        redrawRequested = true;
        return;
    }

    uint8_t payload[2] = {static_cast<uint8_t>(selectedMission), 1};
    bsp_xl2515_send(CAN_MISSION_START, payload, sizeof(payload));
    set_page(UiPage::Status);
}

void add_button(lv_obj_t* parent,
                const char* text,
                lv_coord_t x,
                lv_coord_t y,
                lv_coord_t width,
                lv_coord_t height,
                uint32_t color,
                lv_event_cb_t callback,
                void* user_data = nullptr,
                const lv_font_t* font = &lv_font_montserrat_20) {
    lv_obj_t* button = lv_btn_create(parent);
    lv_obj_set_size(button, width, height);
    lv_obj_set_pos(button, x, y);
    lv_obj_set_style_bg_color(button, lv_color_hex(color), LV_STATE_DEFAULT);
    lv_obj_set_style_bg_color(button, lv_color_hex(color), LV_STATE_PRESSED);
    lv_obj_set_style_border_width(button, 0, 0);
    lv_obj_set_style_radius(button, 8, 0);
    lv_obj_add_event_cb(button, callback, LV_EVENT_PRESSED, user_data);

    lv_obj_t* label = lv_label_create(button);
    lv_label_set_text(label, text);
    lv_obj_set_style_text_font(label, font, 0);
    lv_obj_set_style_text_color(label, lv_color_hex(kWhite), 0);
    lv_obj_center(label);
}

void render_splash() {
    add_frame(root);

    lv_obj_t* wordmark = add_label(root, "GONZO", &lv_font_montserrat_48, kWhite, 0, 0);
    lv_obj_set_style_text_letter_space(wordmark, 8, 0);
    lv_obj_align(wordmark, LV_ALIGN_CENTER, 0, -12);

    lv_obj_t* accent = lv_obj_create(root);
    lv_obj_remove_style_all(accent);
    lv_obj_set_size(accent, 72, 4);
    lv_obj_set_style_bg_color(accent, lv_color_hex(kLime), 0);
    lv_obj_set_style_bg_opa(accent, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(accent, 2, 0);
    lv_obj_align_to(accent, wordmark, LV_ALIGN_OUT_BOTTOM_MID, 0, 18);

    splashMenuButton = lv_btn_create(root);
    lv_obj_set_size(splashMenuButton, 148, 54);
    lv_obj_set_pos(splashMenuButton, 610, 386);
    lv_obj_set_style_bg_color(splashMenuButton, lv_color_hex(kBlack), LV_STATE_DEFAULT);
    lv_obj_set_style_bg_color(splashMenuButton, lv_color_hex(kLime), LV_STATE_PRESSED);
    lv_obj_set_style_bg_opa(splashMenuButton, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(splashMenuButton, 2, 0);
    lv_obj_set_style_border_color(splashMenuButton, lv_color_hex(kLime), 0);
    lv_obj_set_style_radius(splashMenuButton, 8, 0);
    lv_obj_add_event_cb(splashMenuButton, on_splash_tap, LV_EVENT_PRESSED, nullptr);

    splashMenuLabel = lv_label_create(splashMenuButton);
    lv_label_set_text(splashMenuLabel, "STATUS");
    lv_obj_set_style_text_font(splashMenuLabel, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(splashMenuLabel, lv_color_hex(kLime), LV_STATE_DEFAULT);
    lv_obj_set_style_text_color(splashMenuLabel, lv_color_hex(kBlack), LV_STATE_PRESSED);
    lv_obj_set_style_text_letter_space(splashMenuLabel, 3, 0);
    lv_obj_center(splashMenuLabel);
}

void render_status() {
    add_frame(root);
    add_label(root, "GONZO", &lv_font_montserrat_32, kWhite, 48, 38);
    statusBarModeLabel = add_label(root, "WAIT", &lv_font_montserrat_16, kLime, 310, 49);
    statusBarBatteryIcon = add_label(root, LV_SYMBOL_BATTERY_EMPTY, &lv_font_montserrat_20, kMuted, 534, 46);
    statusBarBatteryLabel = add_label(root, "--.-V", &lv_font_montserrat_16, kWhite, 562, 49);
    heartCanvas = lv_canvas_create(root);
    lv_canvas_set_buffer(heartCanvas, heartBuffer, 24, 24, LV_IMG_CF_TRUE_COLOR);
    lv_obj_set_pos(heartCanvas, 730, 44);
    draw_heart(false);
    add_rule(root, 48, 94, 704);

    add_label(root, "OPERATING MODE", &lv_font_montserrat_14, kMuted, 50, 116);
    modeValueLabel = add_label(root, "WAITING FOR NODE 1", &lv_font_montserrat_32, kWhite, 50, 142);

    add_label(root, "SELECTED TASK", &lv_font_montserrat_14, kMuted, 50, 218);
    missionValueLabel = add_label(root, "NO TASK SELECTED", &lv_font_montserrat_20, kWhite, 50, 244);

    add_label(root, "NODE 1 LINK", &lv_font_montserrat_14, kMuted, 420, 218);
    nodeValueLabel = add_label(root, "WAITING", &lv_font_montserrat_20, kMuted, 420, 244);

    add_label(root, "LAST FAULT REPORT", &lv_font_montserrat_14, kMuted, 50, 302);
    faultValueLabel = add_label(root, "NO REPORT", &lv_font_montserrat_20, kMuted, 50, 328);

    add_label(root, "TOUCH INPUT", &lv_font_montserrat_14, kMuted, 420, 302);
    touchValueLabel = add_label(root, "NOT SEEN", &lv_font_montserrat_20, kMuted, 420, 328);

    add_button(root, "E-STOP", 50, 386, 148, 54, kRed, on_estop);
    add_button(root, "MENU", 610, 386, 148, 54, kGreen, on_open_menu);
}

void render_menu() {
    add_frame(root);
    add_label(root, "SYSTEM MENU", &lv_font_montserrat_32, kWhite, 48, 36);
    add_label(root, "TASKS AND SAFETY", &lv_font_montserrat_14, kLime, 50, 78);
    add_rule(root, 48, 104, 704);

    constexpr MissionID missions[] = {
        MISSION_SBC1, MISSION_SBC2, MISSION_SBC3,
        MISSION_PCC, MISSION_TEST, MISSION_MAGELLAN
    };
    constexpr lv_coord_t x_positions[] = {50, 410};
    constexpr lv_coord_t y_positions[] = {126, 198, 270};

    for (uint8_t index = 0; index < sizeof(missions) / sizeof(missions[0]); index++) {
        const uint8_t column = index % 2;
        const uint8_t row = index / 2;
        const uintptr_t mission = static_cast<uintptr_t>(missions[index]);
        add_button(root,
                   mission_name(missions[index]),
                   x_positions[column],
                   y_positions[row],
                   320,
                   58,
                   kDim,
                   on_select_mission,
                   reinterpret_cast<void*>(mission),
                   &lv_font_montserrat_16);
    }

    add_button(root, "E-STOP", 50, 350, 320, 64, kRed, on_estop, nullptr, &lv_font_montserrat_20);
    if (modeReceived && robotMode == RobotMode::ESTOP) {
        add_button(root, "CLEAR E-STOP", 410, 350, 320, 64, kGreen, on_clear_request);
    }
    add_button(root, "BACK", 610, 418, 120, 30, kDim, on_back_to_status, nullptr, &lv_font_montserrat_14);
}

void render_mission_confirm() {
    add_frame(root);
    add_label(root, "TASK SELECTED", &lv_font_montserrat_32, kWhite, 48, 38);
    add_rule(root, 48, 94, 704);
    add_label(root, mission_name(selectedMission), &lv_font_montserrat_32, kLime, 50, 130);
    confirmStateLabel = add_label(root, "WAITING FOR NODE 1 ACK", &lv_font_montserrat_20, kMuted, 50, 208);

    const uint32_t now_ms = to_ms_since_boot(get_absolute_time());
    const bool can_start = selectedMissionAcknowledged && mode_is_fresh_standby(now_ms);
    add_button(root,
               can_start ? "CONFIRM START" : "START LOCKED",
               410,
               322,
               320,
               76,
               can_start ? kGreen : kDim,
               on_mission_start,
               nullptr,
               &lv_font_montserrat_20);
    add_button(root, "BACK TO TASKS", 50, 338, 230, 54, kDim, on_back_to_menu, nullptr, &lv_font_montserrat_16);
}

void render_clear_confirm() {
    add_frame(root);
    add_label(root, "CLEAR E-STOP?", &lv_font_montserrat_32, kWhite, 48, 38);
    add_rule(root, 48, 94, 704);
    add_label(root, "Confirm only after the stop condition is safe.",
              &lv_font_montserrat_20, kMuted, 50, 138);
    add_button(root, "CONFIRM CLEAR", 410, 322, 320, 76, kGreen, on_clear_confirm,
               nullptr, &lv_font_montserrat_20);
    add_button(root, "CANCEL", 50, 338, 230, 54, kDim, on_back_to_menu, nullptr,
               &lv_font_montserrat_16);
}

void render_page() {
    modeValueLabel = nullptr;
    missionValueLabel = nullptr;
    nodeValueLabel = nullptr;
    faultValueLabel = nullptr;
    confirmStateLabel = nullptr;
    touchValueLabel = nullptr;
    statusBarModeLabel = nullptr;
    statusBarBatteryLabel = nullptr;
    statusBarBatteryIcon = nullptr;
    heartCanvas = nullptr;
    splashMenuButton = nullptr;
    splashMenuLabel = nullptr;

    lv_obj_clean(root);
    lv_obj_set_style_bg_color(root, lv_color_hex(kBlack), 0);
    lv_obj_set_style_bg_opa(root, LV_OPA_COVER, 0);
    lv_obj_clear_flag(root, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_clear_flag(root, LV_OBJ_FLAG_CLICKABLE);

    switch (currentPage) {
    case UiPage::Splash: render_splash(); break;
    case UiPage::Status: render_status(); break;
    case UiPage::Menu: render_menu(); break;
    case UiPage::MissionConfirm: render_mission_confirm(); break;
    case UiPage::ClearConfirm: render_clear_confirm(); break;
    }

    lv_scr_load(root);
}

void refresh_live_labels(uint32_t now_ms) {
    if (statusBarModeLabel != nullptr) {
        const bool fresh_mode = modeReceived && node1_online(now_ms) && now_ms - lastModeMs < kNode1TimeoutMs;
        const char* bar_mode = !fresh_mode ? "WAIT" : robotMode == RobotMode::STBY ? "IDLE" : mode_name();
        lv_label_set_text(statusBarModeLabel, bar_mode);
    }
    const bool battery_fresh = batteryReceived && now_ms - lastBatteryMs < kTelemetryTimeoutMs;
    if (statusBarBatteryLabel != nullptr) {
        if (battery_fresh) {
            lv_label_set_text_fmt(statusBarBatteryLabel, "%.1fV", batteryVolts);
        } else {
            lv_label_set_text(statusBarBatteryLabel, "--.-V");
        }
    }
    if (statusBarBatteryIcon != nullptr) {
        lv_label_set_text(statusBarBatteryIcon, battery_fresh ? LV_SYMBOL_BATTERY_FULL : LV_SYMBOL_BATTERY_EMPTY);
        lv_obj_set_style_text_color(statusBarBatteryIcon, lv_color_hex(battery_fresh ? kLime : kMuted), 0);
    }
    if (heartCanvas != nullptr) {
        draw_heart(lastCanTrafficMs != 0 && now_ms - lastCanTrafficMs < kCanTrafficTimeoutMs);
    }
    if (modeValueLabel != nullptr) {
        const bool online = node1_online(now_ms);
        const char* text = !online ? "NODE 1 OFFLINE" :
                           !modeReceived || now_ms - lastModeMs >= kNode1TimeoutMs
                               ? "MODE NOT REPORTED"
                               : mode_name();
        lv_label_set_text(modeValueLabel, text);
        const uint32_t color = !online ? kRed :
                               modeReceived && robotMode == RobotMode::ESTOP ? kRed :
                               modeReceived && robotMode == RobotMode::FAULT ? 0xF29B38 :
                               modeReceived && robotMode == RobotMode::AUTO ? kLime : kWhite;
        lv_obj_set_style_text_color(modeValueLabel, lv_color_hex(color), 0);
    }
    if (missionValueLabel != nullptr) {
        lv_label_set_text(missionValueLabel, mission_name(currentMission));
    }
    if (nodeValueLabel != nullptr) {
        lv_label_set_text(nodeValueLabel, node1_online(now_ms) ? "ONLINE" : "NO HEARTBEAT");
    }
    if (faultValueLabel != nullptr) {
        if (faultsReceived) {
            lv_label_set_text_fmt(faultValueLabel, "0x%02X (LAST REPORT)", lastFaultBits);
        } else {
            lv_label_set_text(faultValueLabel, "NO REPORT");
        }
    }
    if (confirmStateLabel != nullptr) {
        if (!selectedMissionAcknowledged) {
            lv_label_set_text(confirmStateLabel, "WAITING FOR NODE 1 ACK");
        } else if (mode_is_fresh_standby(now_ms)) {
            lv_label_set_text(confirmStateLabel, "NODE 1 READY - CONFIRM TO START");
        } else {
            lv_label_set_text(confirmStateLabel, "START REQUIRES FRESH STANDBY");
        }
    }
    if (touchValueLabel != nullptr) {
        lv_label_set_text(touchValueLabel, touchDetected ? "DETECTED" : "NOT SEEN");
        lv_obj_set_style_text_color(touchValueLabel, lv_color_hex(touchDetected ? kLime : kMuted), 0);
    }
}

void poll_can(uint32_t now_ms) {
    uint32_t can_id = 0;
    uint8_t data[8] = {};
    uint8_t length = 0;

    for (uint8_t frames = 0; frames < 4 && bsp_xl2515_recv(&can_id, data, &length); frames++) {
        lastCanTrafficMs = now_ms;
        if (can_id == CAN_NODE1_HEARTBEAT) {
            lastNode1HeartbeatMs = now_ms;
        } else if (can_id == CAN_SYSTEM_MODE && length >= 1 && data[0] <= static_cast<uint8_t>(RobotMode::ESTOP)) {
            robotMode = static_cast<RobotMode>(data[0]);
            modeReceived = true;
            lastModeMs = now_ms;
        } else if (can_id == CAN_SYSTEM_FAULTS && length >= 1) {
            lastFaultBits = data[0];
            faultsReceived = true;
        } else if (can_id == CAN_POWER_VBAT && length >= 4) {
            float received_voltage = 0.0f;
            memcpy(&received_voltage, data, sizeof(received_voltage));
            if (std::isfinite(received_voltage)) {
                batteryVolts = received_voltage;
                batteryReceived = true;
                lastBatteryMs = now_ms;
            }
        } else if (can_id == CAN_MISSION_ACK && length >= 1 && data[0] > MISSION_NONE && data[0] < MISSION_COUNT) {
            currentMission = static_cast<MissionID>(data[0]);
            if (currentMission == selectedMission) {
                selectedMissionAcknowledged = true;
            }
        } else if (can_id == CAN_MISSION_COMPLETE) {
            currentMission = MISSION_NONE;
        }
    }
}

}  // namespace

int main() {
    set_cpu_clock(260);
    stdio_init_all();
    bsp_i2c_init();

    lv_init();
    lv_port_disp_init();
    lv_port_indev_init();

    static repeating_timer lvgl_timer;
    add_repeating_timer_ms(kLvglTickMs, lvgl_tick_callback, nullptr, &lvgl_timer);

    root = lv_obj_create(nullptr);
    lv_scr_load(root);
    render_page();
    lv_timer_handler();
    sleep_ms(100);

    bsp_xl2515_init_all(KBPS250);

    while (true) {
        const uint32_t now_ms = to_ms_since_boot(get_absolute_time());
        if (currentPage == UiPage::Splash && splashLaunchPending &&
            static_cast<int32_t>(now_ms - splashLaunchAtMs) >= 0) {
            set_page(UiPage::Status);
        }
        poll_can(now_ms);
        if (redrawRequested) {
            render_page();
            redrawRequested = false;
        }
        if (now_ms - lastDashboardRefreshMs >= kDashboardRefreshMs) {
            lastDashboardRefreshMs = now_ms;
            refresh_live_labels(now_ms);
        }

        lv_timer_handler();
        if (lv_port_indev_consume_touch()) {
            touchDetected = true;
            if (currentPage == UiPage::Splash) {
                launch_splash_menu();
            }
        }
        sleep_ms(kLvglTickMs);
    }
}
