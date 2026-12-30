#include <cstdint>

#include "hardware/clocks.h"
#include "lvgl.h"
#include "pico/stdlib.h"

#include "bsp_i2c.h"
#include "bsp_gt911.h"
#include "bsp_xl2515.h"
#include "lv_port_disp.h"
#include "lv_port_indev.h"

namespace {

constexpr uint32_t kPollMs = 10;
constexpr uint32_t kBlinkMs = 500;
constexpr uint32_t kPressFeedbackMs = 120;
constexpr uint32_t kCanTrafficTimeoutMs = 1200;
constexpr uint8_t kMaxCanFramesPerLoop = 4;
constexpr uint32_t kBlack = 0x000000;
constexpr uint32_t kWhite = 0xF2F4EF;
constexpr uint32_t kMuted = 0xA1AAA5;
constexpr uint32_t kLime = 0xB6E647;
constexpr uint32_t kDim = 0x252A27;

enum class Page : uint8_t { Splash, Status };

Page page = Page::Splash;
lv_obj_t* button = nullptr;
lv_obj_t* buttonLabel = nullptr;
lv_obj_t* rawCountLabel = nullptr;
lv_obj_t* lvglCountLabel = nullptr;
lv_obj_t* loopDot = nullptr;
lv_obj_t* canStatusLabel = nullptr;
lv_obj_t* controllerLabel = nullptr;
uint32_t rawTouchCount = 0;
uint32_t buttonPressCount = 0;
uint32_t buttonPressedUntil = 0;
uint32_t showStatusAt = 0;
uint32_t lastBlinkAt = 0;
uint32_t lastCanFrameAt = 0;
uint32_t canFrameCount = 0;
bool loopDotOn = false;

void set_cpu_clock(uint32_t frequency_mhz) {
    set_sys_clock_khz(frequency_mhz * 1000, true);
    clock_configure(clk_peri,
                    0,
                    CLOCKS_CLK_PERI_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS,
                    frequency_mhz * 1000000,
                    frequency_mhz * 1000000);
}

bool lvgl_tick_callback(struct repeating_timer*) {
    lv_tick_inc(kPollMs);
    return true;
}

lv_obj_t* make_label(lv_obj_t* parent, const char* text, const lv_font_t* font,
                     uint32_t color, lv_coord_t x, lv_coord_t y) {
    lv_obj_t* label = lv_label_create(parent);
    lv_label_set_text(label, text);
    lv_obj_set_style_text_font(label, font, 0);
    lv_obj_set_style_text_color(label, lv_color_hex(color), 0);
    lv_obj_set_pos(label, x, y);
    return label;
}

void add_frame(lv_obj_t* screen) {
    lv_obj_t* frame = lv_obj_create(screen);
    lv_obj_remove_style_all(frame);
    lv_obj_set_size(frame, 760, 440);
    lv_obj_set_pos(frame, 20, 20);
    lv_obj_set_style_bg_opa(frame, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(frame, 2, 0);
    lv_obj_set_style_border_color(frame, lv_color_hex(kLime), 0);
    lv_obj_set_style_radius(frame, 8, 0);
    lv_obj_clear_flag(frame, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
}

void on_button_event(lv_event_t* event) {
    if (lv_event_get_code(event) != LV_EVENT_PRESSED) {
        return;
    }
    ++buttonPressCount;
    buttonPressedUntil = to_ms_since_boot(get_absolute_time()) + kPressFeedbackMs;
    showStatusAt = buttonPressedUntil;
    lv_label_set_text_fmt(lvglCountLabel, "BUTTON PRESSES: %lu",
                          static_cast<unsigned long>(buttonPressCount));
}

void build_screen() {
    lv_obj_t* screen = lv_obj_create(nullptr);
    lv_obj_set_style_bg_color(screen, lv_color_hex(kBlack), 0);
    lv_obj_set_style_bg_opa(screen, LV_OPA_COVER, 0);
    lv_obj_clear_flag(screen, LV_OBJ_FLAG_SCROLLABLE);
    add_frame(screen);

    loopDot = lv_obj_create(screen);
    lv_obj_remove_style_all(loopDot);
    lv_obj_set_size(loopDot, 16, 16);
    lv_obj_set_pos(loopDot, 736, 44);
    lv_obj_set_style_radius(loopDot, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_opa(loopDot, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(loopDot, lv_color_hex(kDim), 0);

    if (page == Page::Splash) {
        lv_obj_t* title = make_label(screen, "GONZO", &lv_font_montserrat_48, kWhite, 0, 0);
        lv_obj_set_style_text_letter_space(title, 8, 0);
        lv_obj_align(title, LV_ALIGN_CENTER, 0, -75);

        rawCountLabel = make_label(screen, "RAW TOUCH: 0", &lv_font_montserrat_16,
                                   kMuted, 48, 104);
        controllerLabel = make_label(screen, "GT911: CHECKING", &lv_font_montserrat_16,
                         kMuted, 48, 136);
        lvglCountLabel = make_label(screen, "BUTTON PRESSES: 0", &lv_font_montserrat_16,
                                    kMuted, 520, 104);

        button = lv_btn_create(screen);
        lv_obj_set_size(button, 220, 68);
        lv_obj_align(button, LV_ALIGN_CENTER, 0, 70);
        lv_obj_set_style_bg_color(button, lv_color_hex(kBlack), LV_STATE_DEFAULT);
        lv_obj_set_style_bg_color(button, lv_color_hex(kLime), LV_STATE_PRESSED);
        lv_obj_set_style_border_width(button, 2, 0);
        lv_obj_set_style_border_color(button, lv_color_hex(kLime), 0);
        lv_obj_set_style_radius(button, 8, 0);
        lv_obj_add_event_cb(button, on_button_event, LV_EVENT_PRESSED, nullptr);

        buttonLabel = lv_label_create(button);
        lv_label_set_text(buttonLabel, "STATUS");
        lv_obj_set_style_text_font(buttonLabel, &lv_font_montserrat_20, 0);
        lv_obj_set_style_text_color(buttonLabel, lv_color_hex(kLime), LV_STATE_DEFAULT);
        lv_obj_set_style_text_color(buttonLabel, lv_color_hex(kBlack), LV_STATE_PRESSED);
        lv_obj_center(buttonLabel);
    } else {
        lv_obj_t* title = make_label(screen, "STATUS PAGE", &lv_font_montserrat_32,
                                     kWhite, 0, 0);
        lv_obj_center(title);
        canStatusLabel = make_label(screen, "CAN: NO TRAFFIC", &lv_font_montserrat_20,
                        kMuted, 48, 120);
        controllerLabel = make_label(screen, "GT911: CHECKING", &lv_font_montserrat_16,
                         kMuted, 48, 158);
        rawCountLabel = make_label(screen, "RAW TOUCH SAMPLES: 0", &lv_font_montserrat_20,
                                   kLime, 48, 365);
        lvglCountLabel = make_label(screen, "BUTTON PRESSES: 0", &lv_font_montserrat_20,
                                    kLime, 430, 365);
    }

    lv_scr_load(screen);
}

void poll_can(uint32_t now) {
    uint32_t canId = 0;
    uint8_t data[8] = {};
    uint8_t length = 0;

    for (uint8_t frame = 0; frame < kMaxCanFramesPerLoop &&
         bsp_xl2515_recv(&canId, data, &length); ++frame) {
        (void)canId;
        (void)data;
        (void)length;
        lastCanFrameAt = now;
        ++canFrameCount;
    }

    if (canStatusLabel != nullptr) {
        const bool trafficRecent = lastCanFrameAt != 0 && now - lastCanFrameAt < kCanTrafficTimeoutMs;
        lv_label_set_text_fmt(canStatusLabel, trafficRecent ? "CAN: ACTIVE (%lu frames)" : "CAN: NO TRAFFIC",
                              static_cast<unsigned long>(canFrameCount));
        lv_obj_set_style_text_color(canStatusLabel, lv_color_hex(trafficRecent ? kLime : kMuted), 0);
    }
}

void count_raw_touch() {
    ++rawTouchCount;
    if (rawCountLabel != nullptr) {
        lv_label_set_text_fmt(rawCountLabel,
                              page == Page::Splash ? "RAW TOUCH: %lu" : "RAW TOUCH SAMPLES: %lu",
                              static_cast<unsigned long>(rawTouchCount));
    }
    if (page == Page::Splash) {
        if (button != nullptr) {
            lv_obj_add_state(button, LV_STATE_PRESSED);
        }
        buttonPressedUntil = to_ms_since_boot(get_absolute_time()) + kPressFeedbackMs;
        showStatusAt = buttonPressedUntil;
    }
}

void update_loop_indicator(uint32_t now) {
    if (now - lastBlinkAt < kBlinkMs) {
        return;
    }
    lastBlinkAt = now;
    loopDotOn = !loopDotOn;
    lv_obj_set_style_bg_color(loopDot, lv_color_hex(loopDotOn ? kLime : kDim), 0);
}

}  // namespace

int main() {
    set_cpu_clock(260);
    stdio_init_all();
    bsp_i2c_init();
    lv_init();
    lv_port_disp_init();
    lv_port_indev_init();

    static repeating_timer tick_timer;
    add_repeating_timer_ms(kPollMs, lvgl_tick_callback, nullptr, &tick_timer);
    build_screen();

    bsp_xl2515_init_all(KBPS250);

    while (true) {
        const uint32_t now = to_ms_since_boot(get_absolute_time());
        poll_can(now);
        if (controllerLabel != nullptr) {
            const bool ready = bsp_gt911_is_ready();
            lv_label_set_text(controllerLabel, ready ? "GT911: DETECTED / POLLING" : "GT911: NOT DETECTED");
            lv_obj_set_style_text_color(controllerLabel, lv_color_hex(ready ? kLime : kMuted), 0);
        }
        if (lv_port_indev_consume_touch()) {
            count_raw_touch();
        }
        if (button != nullptr) {
            if (now < buttonPressedUntil) {
                lv_obj_add_state(button, LV_STATE_PRESSED);
            } else {
                lv_obj_clear_state(button, LV_STATE_PRESSED);
            }
        }
        if (page == Page::Splash && showStatusAt != 0 && now >= showStatusAt) {
            page = Page::Status;
            build_screen();
            showStatusAt = 0;
        }
        update_loop_indicator(now);
        lv_timer_handler();
        sleep_ms(kPollMs);
    }
}
