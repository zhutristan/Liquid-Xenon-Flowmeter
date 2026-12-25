/**
 * LNTF ultrasonic flowmeter -- live dashboard for the Waveshare
 * ESP32-S3-Touch-LCD-5 (800x480).
 *
 * Polls the Teensy 4.1 over I2C (this board is the master, the Teensy is a
 * slave at address 0x42 -- see the "Display link" comment block at the top
 * of firmware/src/lntf_flowmeter_firmware.ino) and renders TOF up/down,
 * TDIFF, ping count, drive frequency, path length, and computed flow
 * velocity in a Jarvis-dashboard-matching red/electric-blue cyberpunk LVGL
 * UI (see dashboard_ui.cpp).
 *
 * Wiring: Teensy pin 18 (SDA) / 19 (SCL) / GND -- to this board's terminal
 * block SDA / SCL / GND. See README.md; the exact GPIO numbers below
 * (LINK_SDA/LINK_SCL) are a best-effort guess from the real schematic, not
 * yet confirmed against the physical board -- the boot-time I2C scan below
 * exists specifically to verify or correct that guess. Open the Serial
 * Monitor after flashing and check what it finds.
 */

#include <Arduino.h>
#include <Wire.h>
#include <esp_display_panel.hpp>
#include <lvgl.h>
#include "board/esp_panel_board_default_config.hpp"
#include "lvgl_v8_port.h"
#include "dashboard_ui.h"

using namespace esp_panel::drivers;
using namespace esp_panel::board;

// Best-effort guess, from the board's real schematic PDF (nets literally
// named "SDA"/"SCL" with I2C pull-ups on these two module pins) -- NOT yet
// confirmed against this specific physical unit. Change these if the boot
// scan below (or a continuity check against the terminal block) says
// otherwise.
static const int LINK_SDA = 8;
static const int LINK_SCL = 9;

static const uint8_t TEENSY_I2C_ADDR = 0x42;
static const uint8_t LINK_MAGIC = 0xF1;
static const uint32_t POLL_INTERVAL_MS = 120;
static const uint32_t LINK_TIMEOUT_MS = 1500; // no good packet this long -> "NO SIGNAL"

// Mirrors FlowLinkPacket in lntf_flowmeter_firmware.ino byte-for-byte.
struct __attribute__((packed)) FlowLinkPacket {
    uint8_t magic;
    uint32_t seq;
    uint8_t mode;
    float up_avg_ns;
    float down_avg_ns;
    float tof_diff_ns;
    float tof_diff_avg_ns;
    uint8_t timed_out;
    uint32_t freq_hz;
};

static uint32_t s_lastGoodMs = 0;

static void scanI2cBus() {
    Serial.printf("Scanning I2C bus on SDA=%d SCL=%d ...\n", LINK_SDA, LINK_SCL);
    int found = 0;
    for (uint8_t addr = 1; addr < 127; addr++) {
        Wire.beginTransmission(addr);
        if (Wire.endTransmission() == 0) {
            Serial.printf("  found device at 0x%02X%s\n", addr,
                          addr == TEENSY_I2C_ADDR ? "  <-- this is the Teensy!" : "");
            found++;
        }
    }
    if (found == 0) {
        Serial.println("  nothing found -- either nothing's wired yet, or LINK_SDA/LINK_SCL"
                        " above are the wrong pins for this board's terminal block.");
    }
}

static void pollTeensy() {
    static uint32_t lastPoll = 0;
    uint32_t now = millis();
    if (now - lastPoll < POLL_INTERVAL_MS) return;
    lastPoll = now;

    FlowLinkPacket pkt;
    uint8_t n = Wire.requestFrom((int)TEENSY_I2C_ADDR, (int)sizeof(pkt));
    if (n != sizeof(pkt)) return; // Teensy not present / not answering
    Wire.readBytes((uint8_t *)&pkt, sizeof(pkt));
    if (pkt.magic != LINK_MAGIC) return; // torn/garbage read, wait for the next poll

    s_lastGoodMs = now;
    FlowSample sample;
    sample.seq = pkt.seq;
    sample.mode = pkt.mode;
    sample.up_avg_ns = pkt.up_avg_ns;
    sample.down_avg_ns = pkt.down_avg_ns;
    sample.tof_diff_ns = pkt.tof_diff_ns;
    sample.tof_diff_avg_ns = pkt.tof_diff_avg_ns;
    sample.timed_out = pkt.timed_out != 0;
    sample.freq_hz = pkt.freq_hz;

    lvgl_port_lock(-1);
    Dashboard::pushSample(sample);
    lvgl_port_unlock();
}

void setup() {
    Serial.begin(115200);
    delay(300); // give the USB CDC Serial Monitor a moment to attach

    Wire.begin(LINK_SDA, LINK_SCL);
    Wire.setClock(100000);
    scanI2cBus();

    Serial.println("Initializing board");
    // This board's GT911 touch controller isn't needed for a read-only
    // dashboard, and disabling it up front matches eve_eyes' proven
    // working init path on this exact board family.
    BoardConfig config = ESP_PANEL_BOARD_DEFAULT_CONFIG;
    config.touch = std::nullopt;
    Board *board = new Board(config);
    board->init();
    assert(board->begin());

    Serial.println("Initializing LVGL");
    lvgl_port_init(board->getLCD(), board->getTouch());

    Serial.println("Building dashboard");
    lvgl_port_lock(-1);
    Dashboard::begin(lv_scr_act());
    lvgl_port_unlock();

    Serial.println("Polling the Teensy over I2C...");
}

void loop() {
    pollTeensy();

    static uint32_t lastTick = 0;
    uint32_t now = millis();
    if (now - lastTick >= 250) {
        lastTick = now;
        bool linked = (s_lastGoodMs != 0) && (now - s_lastGoodMs < LINK_TIMEOUT_MS);
        lvgl_port_lock(-1);
        Dashboard::tick(linked, s_lastGoodMs ? (now - s_lastGoodMs) : 0);
        lvgl_port_unlock();
    }

    delay(5);
}
