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

#include "health.h"
extern "C" bool panel_begin(const uint16_t*);
extern "C" bool panel_read(unsigned, uint16_t*, uint8_t*, uint8_t*);
extern "C" void panel_reply(uint16_t, uint8_t*, uint8_t);

namespace {
PanelHealth health;
lv_obj_t* voltage;


constexpr uint32_t kLvglTickMs = 10;
constexpr uint32_t kNode1TimeoutMs = 1500;
constexpr uint32_t kBlack = 0, kWhite = 0xF2F4EF, kLime = 0xB6E647;
constexpr uint32_t kRed = 0xFF4141, kAmber = 0xFFB440, kDim = 0x777777;
constexpr uint32_t kHoldMs = 1000;

lv_obj_t *root, *frame, *dot, *home, *maintenance, *popup;
lv_obj_t *stateLabel, *resetButton, *progress, *hint;
enum class State { Unknown, Clear, Active };
State state = State::Unknown;
bool received = false, stopped = false, holding = false;
uint32_t lastModeMs, pressedMs;

uint32_t millis_now() { return to_ms_since_boot(get_absolute_time()); }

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

void add_frame(lv_obj_t* parent) {
    frame = lv_obj_create(parent);
    lv_obj_remove_style_all(frame);
    lv_obj_set_size(frame, 760, 440);
    lv_obj_set_pos(frame, 20, 20);
    lv_obj_set_style_bg_opa(frame, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(frame, 2, 0);
    lv_obj_set_style_border_color(frame, lv_color_hex(kLime), 0);
    lv_obj_set_style_radius(frame, 8, 0);
    lv_obj_clear_flag(frame, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
}

void cancel_hold() {
    holding = false;
    lv_bar_set_value(progress, 0, LV_ANIM_OFF);
}

void display(State next) {
    cancel_hold();
    state = next;
    const bool active = state == State::Active;
    const bool unknown = state == State::Unknown;
    const auto color = lv_color_hex(unknown ? kAmber : active ? kRed : kLime);
    lv_obj_set_style_bg_color(dot, lv_color_hex(unknown ? kAmber : kLime), 0);
    // Retain the last confirmed red border through a communication loss.
    lv_obj_set_style_border_color(frame, lv_color_hex(stopped ? kRed : kLime), 0);
    lv_label_set_text(stateLabel, unknown ? "UNKNOWN" : active ? "ACTIVE" : "CLEAR");
    lv_obj_set_style_text_color(stateLabel, color, 0);
    lv_obj_set_style_bg_color(resetButton, lv_color_hex(active ? kLime : kDim), 0);
    lv_label_set_text(hint, active ? "Hold RESET for 1 second" :
                           unknown ? "Waiting for Node 1" : "");
}

void poll_can() {
    uint32_t now = millis_now();
    if (received && now - lastModeMs >= kNode1TimeoutMs) {
        received = false;
        display(State::Unknown);
    }
    const int previous = health.tenths;
    health.expire(now);
    for (unsigned slot=0; slot<2; ++slot) {
        uint16_t id;
        uint8_t bytes[8], len, response[6];
        if (!panel_read(slot,&id,bytes,&len)) continue;
        if (id == CAN_SYSTEM_MODE && len == 1 &&
            bytes[0] <= static_cast<uint8_t>(RobotMode::ESTOP)) {
            received = true;
            lastModeMs = now;
            stopped = bytes[0] == static_cast<uint8_t>(RobotMode::ESTOP);
            State next = stopped ? State::Active : State::Clear;
            if (next != state) display(next);
        } else if (health.reply(id, bytes, len, received, response)) {
            panel_reply(CAN_NODE_REPLY, response, sizeof response);
        } else {
            health.sample(id, bytes, len, now);
        }
    }
    if (previous != health.tenths) {
        if (health.tenths < 0) lv_label_set_text(voltage, "--.- V");
        else lv_label_set_text_fmt(voltage, "%d.%d V", health.tenths/10, health.tenths%10);
    }
}

void send_empty(uint16_t id) {
    uint8_t dummy = 0;
    bsp_xl2515_send(id, &dummy, 0);
}

void stop(lv_event_t*) {
    cancel_hold();
    send_empty(CAN_ESTOP_COMMAND);
}

void reset_event(lv_event_t* event) {
    const auto code = lv_event_get_code(event);
    const uint32_t now = millis_now();
    if (state != State::Active || now - lastModeMs >= kNode1TimeoutMs ||
        !lv_obj_has_flag(popup, LV_OBJ_FLAG_HIDDEN)) {
        cancel_hold();
        return;
    }
    if (code == LV_EVENT_PRESSED) {
        pressedMs = now;
        holding = true;
        lv_label_set_text(hint, "Hold RESET for 1 second");
    } else if (code == LV_EVENT_RELEASED || code == LV_EVENT_PRESS_LOST) {
        cancel_hold();
    } else if (code == LV_EVENT_PRESSING && holding) {
        const uint32_t elapsed = now - pressedMs;
        if (elapsed >= kHoldMs) {
            holding = false;
            lv_bar_set_value(progress, 100, LV_ANIM_OFF);
            send_empty(CAN_ESTOP_CLEAR);
            lv_label_set_text(hint, "Reset requested - awaiting clear");
        } else {
            lv_bar_set_value(progress, elapsed / 10, LV_ANIM_OFF);
        }
    }
}

void show(lv_obj_t* obj, bool visible) {
    if (visible) lv_obj_clear_flag(obj, LV_OBJ_FLAG_HIDDEN);
    else lv_obj_add_flag(obj, LV_OBJ_FLAG_HIDDEN);
}

void menu(lv_event_t*) {
    cancel_hold();
    show(popup, true);
    show(resetButton, false);
    show(progress, false);
}
void navigate(lv_event_t* event) {
    const bool service = lv_event_get_user_data(event) == maintenance;
    show(home, !service);
    show(maintenance, service);
    show(resetButton, true);
    show(progress, true);
    show(popup, false);
}

lv_obj_t* panel(int x, int y, int w, int h) {
    auto p = lv_obj_create(root);
    lv_obj_remove_style_all(p);
    lv_obj_clear_flag(p, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_pos(p, x, y);
    lv_obj_set_size(p, w, h);
    lv_obj_set_style_bg_color(p, lv_color_hex(kBlack), 0);
    lv_obj_set_style_bg_opa(p, LV_OPA_COVER, 0);
    return p;
}

lv_obj_t* button(lv_obj_t* parent, const char* text, int x, int y, uint32_t color,
                 lv_event_cb_t cb, lv_event_code_t trigger, void* destination = nullptr,
                 int width = 148) {
    auto b = lv_btn_create(parent);
    lv_obj_set_size(b, width, 54);
    lv_obj_set_pos(b, x, y);
    lv_obj_clear_flag(b, LV_OBJ_FLAG_PRESS_LOCK | LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_bg_color(b, lv_color_hex(color), 0);
    lv_obj_set_style_radius(b, 8, 0);
    lv_obj_add_event_cb(b, cb, trigger, destination);
    auto label = add_label(b, text, &lv_font_montserrat_20, kBlack, 0, 0);
    lv_obj_center(label);
    return b;
}

void build_ui() {
    root = lv_scr_act();
    lv_obj_set_style_bg_color(root, lv_color_hex(kBlack), 0);
    lv_obj_clear_flag(root, LV_OBJ_FLAG_SCROLLABLE);
    add_frame(root);
    voltage = add_label(root, "--.- V", &lv_font_montserrat_20, kWhite, 610, 38);
    lv_obj_set_width(voltage, 110);
    lv_obj_set_style_text_align(voltage, LV_TEXT_ALIGN_RIGHT, 0);
    dot = panel(734, 42, 16, 16);
    lv_obj_set_style_radius(dot, LV_RADIUS_CIRCLE, 0);
    home = panel(40, 66, 720, 306);
    lv_obj_t* wordmark = add_label(home, "GONZO", &lv_font_montserrat_48, kWhite, 0, 0);
    lv_obj_set_style_text_letter_space(wordmark, 8, 0);
    lv_obj_align(wordmark, LV_ALIGN_CENTER, 0, 9);

    lv_obj_t* accent = lv_obj_create(home);
    lv_obj_remove_style_all(accent);
    lv_obj_set_size(accent, 72, 4);
    lv_obj_set_style_bg_color(accent, lv_color_hex(kLime), 0);
    lv_obj_set_style_bg_opa(accent, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(accent, 2, 0);
    lv_obj_align_to(accent, wordmark, LV_ALIGN_OUT_BOTTOM_MID, 0, 18);
    maintenance = panel(40, 66, 720, 306);
    auto title = add_label(maintenance, "MAINTENANCE", &lv_font_montserrat_20, kLime, 0, 0);
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 0);
    add_label(maintenance, "E-Stop State", &lv_font_montserrat_20, kWhite, 60, 82);
    stateLabel = add_label(maintenance, "", &lv_font_montserrat_20, kWhite, 528, 82);
    add_label(maintenance, "E-Stop Reset", &lv_font_montserrat_20, kWhite, 60, 163);
    resetButton = button(maintenance, "RESET", 510, 148, kDim, reset_event, LV_EVENT_ALL);
    progress = lv_bar_create(maintenance);
    lv_obj_set_pos(progress, 510, 213);
    lv_obj_set_size(progress, 148, 6);
    lv_obj_set_style_bg_color(progress, lv_color_hex(kLime), LV_PART_INDICATOR);
    hint = add_label(maintenance, "", &lv_font_montserrat_20, kWhite, 60, 248);
    show(maintenance, false);

    popup = panel(42, 222, 258, 150);
    lv_obj_set_style_border_color(popup, lv_color_hex(kLime), 0);
    lv_obj_set_style_border_width(popup, 2, 0);
    lv_obj_set_style_radius(popup, 10, 0);
    button(popup, "Maintenance", 12, 14, kLime, navigate, LV_EVENT_CLICKED, maintenance, 230);
    button(popup, "Close", 12, 78, kWhite, navigate, LV_EVENT_CLICKED, home, 230);
    show(popup, false);
    button(root, "MENU", 42, 386, kLime, menu, LV_EVENT_CLICKED);
    button(root, "E-STOP", 610, 386, kRed, stop, LV_EVENT_PRESSED);
    display(State::Unknown);
}
} // namespace

int main() {
    set_cpu_clock(260);
    stdio_init_all();
    bsp_i2c_init();
    lv_init();
    lv_port_disp_init();
    lv_port_indev_init();
    static repeating_timer timer;
    add_repeating_timer_ms(kLvglTickMs, lvgl_tick_callback, nullptr, &timer);
    // Reserve RXB0 for Node 1. RXB1 handles queries and telemetry.
    const uint16_t filters[] = {CAN_SYSTEM_MODE, CAN_SYSTEM_MODE, CAN_NODE_QUERY,
                                CAN_POWER_VBAT, leftVI, rightVI};
    bool connected = panel_begin(filters);
    uint32_t attempted = millis_now();
    build_ui();
    while (true) {
        if (connected) poll_can();
        else if (millis_now() - attempted >= 2000) {
            attempted = millis_now();
            connected = panel_begin(filters);
        }
        lv_timer_handler();
        sleep_ms(kLvglTickMs);
    }
}
