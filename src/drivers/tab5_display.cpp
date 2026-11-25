#include "drivers/tab5_display.hpp"

#include <Arduino.h>
#include <M5Unified.h>
#include <driver/ppa.h>
#include <esp_heap_caps.h>
#include <lgfx/v1/platforms/esp32p4/Panel_DSI.hpp>
#include <lvgl.h>
#include <algorithm>

extern "C" void* analyzer_lvgl_alloc(size_t bytes) {
    return heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
}

namespace analyzer::tab5 {
namespace {
constexpr int kAlignment = 64;
ppa_client_handle_t accelerator;
void* framebuffer;
unsigned nativeRotation;
uint32_t dmaFlushes;
lv_indev_t* touchDevice;
lv_point_t testPoint, testEnd;
uint32_t testStart, testDuration;
bool testRelease;

void setupAccelerator() {
    auto* panel = M5.Display.getPanel();
    if (!panel || !panel->getBus() || panel->getBus()->busType() != lgfx::bus_type_t::bus_dsi) return;
    const auto& geometry = panel->config();
    nativeRotation = (kRotation + geometry.offset_rotation) & 7;
    if (geometry.panel_width != kHeight || geometry.panel_height != kWidth ||
        (nativeRotation != 1 && nativeRotation != 3)) return;
    framebuffer = static_cast<lgfx::Panel_DSI*>(panel)->config_detail().buffer;
    if (!framebuffer || reinterpret_cast<uintptr_t>(framebuffer) % kAlignment) return;
    ppa_client_config_t config{};
    config.oper_type = PPA_OPERATION_SRM;
    config.data_burst_length = PPA_DATA_BURST_LENGTH_32;
    if (ppa_register_client(&config, &accelerator) == ESP_OK) Serial.println("DISPLAY PPA DMA");
}

void flush(lv_display_t* display, const lv_area_t* area, uint8_t* pixels) {
    const int w = lv_area_get_width(area), h = lv_area_get_height(area);
    bool accelerated = false;
    if (accelerator) {
        ppa_srm_oper_config_t config{};
        config.in.buffer = pixels;
        config.in.pic_w = config.in.block_w = w;
        config.in.pic_h = config.in.block_h = h;
        config.in.srm_cm = PPA_SRM_COLOR_MODE_RGB565;
        config.out.buffer = framebuffer;
        config.out.buffer_size = kWidth * kHeight * sizeof(uint16_t);
        config.out.pic_w = kHeight;
        config.out.pic_h = kWidth;
        config.out.srm_cm = PPA_SRM_COLOR_MODE_RGB565;
        config.scale_x = config.scale_y = 1;
        config.mode = PPA_TRANS_MODE_BLOCKING;
        if (nativeRotation == 3) {
            config.out.block_offset_x = area->y1;
            config.out.block_offset_y = kWidth - 1 - area->x2;
            config.rotation_angle = PPA_SRM_ROTATION_ANGLE_90;
        } else {
            config.out.block_offset_x = kHeight - 1 - area->y2;
            config.out.block_offset_y = area->x1;
            config.rotation_angle = PPA_SRM_ROTATION_ANGLE_270;
        }
        accelerated = ppa_do_scale_rotate_mirror(accelerator, &config) == ESP_OK;
        if (accelerated) ++dmaFlushes;
    }
    if (!accelerated)
        M5.Display.pushImage(area->x1, area->y1, w, h, reinterpret_cast<const lgfx::rgb565_t*>(pixels));
    lv_display_flush_ready(display);
}

void readTouch(lv_indev_t*, lv_indev_data_t* data) {
    if (testRelease) {
        const uint32_t elapsed = millis() - testStart;
        const int travel = std::max(1, static_cast<int>(testDuration) - 150);
        const int progress = std::clamp(static_cast<int>(elapsed) - 50, 0, travel);
        data->point = {testPoint.x + (testEnd.x - testPoint.x) * progress / travel,
                       testPoint.y + (testEnd.y - testPoint.y) * progress / travel};
        const bool down = elapsed < testDuration;
        data->state = down ? LV_INDEV_STATE_PRESSED : LV_INDEV_STATE_RELEASED;
        testRelease = down;
        return;
    }
    const auto touch = M5.Touch.getDetail();
    data->point = {touch.x, touch.y};
    data->state = touch.isPressed() ? LV_INDEV_STATE_PRESSED : LV_INDEV_STATE_RELEASED;
}
}

bool beginDisplay(uint8_t brightness) {
    M5.Display.setRotation(kRotation);
    setBacklight(brightness);
    M5.Display.fillScreen(TFT_BLACK);
    setupAccelerator();
    lv_init();
    lv_tick_set_cb(millis);
    constexpr size_t bytes = kWidth * 56 * sizeof(uint16_t);
    auto* buffer = heap_caps_aligned_alloc(kAlignment, bytes, MALLOC_CAP_8BIT | MALLOC_CAP_SPIRAM);
    if (!buffer) {
        Serial.println("DISPLAY cannot allocate LVGL draw buffer");
        return false;
    }
    auto* display = lv_display_create(kWidth, kHeight);
    lv_display_set_buffers(display, buffer, nullptr, bytes, LV_DISPLAY_RENDER_MODE_PARTIAL);
    lv_display_set_flush_cb(display, flush);
    touchDevice = lv_indev_create();
    lv_indev_set_type(touchDevice, LV_INDEV_TYPE_POINTER);
    lv_indev_set_read_cb(touchDevice, readTouch);
    return true;
}

void setBacklight(uint8_t brightness) { M5.Display.setBrightness(brightness); }

void injectTouch(int x, int y, int endX, int endY, uint32_t duration) {
    testPoint = {x, y};
    testEnd = {endX, endY};
    testStart = millis();
    testDuration = duration;
    testRelease = true;
}

uint32_t acceleratedFlushes() { return dmaFlushes; }

void captureDisplay() {
    static lgfx::rgb565_t native[kWidth];
    static uint16_t scaled[kWidth / 2];
    Serial.printf("SCREEN RGB565 %d %d\n", kWidth / 2, kHeight / 2);
    for (int y = 0; y < kHeight; y += 2) {
        M5.Display.readRect(0, y, kWidth, 1, native);
        for (int x = 0; x < kWidth / 2; ++x) scaled[x] = native[x * 2].raw;
        Serial.write(reinterpret_cast<const uint8_t*>(scaled), sizeof(scaled));
    }
}
}
