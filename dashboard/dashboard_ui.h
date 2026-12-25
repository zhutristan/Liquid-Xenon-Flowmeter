#pragma once
#include <lvgl.h>
#include <stdint.h>

// One reading pushed from the Teensy's Serial1 display link. Fields that
// don't apply to `mode` (e.g. down_avg_ns on a MODE_UP test-bench cycle)
// arrive as 0 and are simply not drawn.
struct FlowSample {
    uint32_t seq;
    uint8_t mode; // 0 = diff, 1 = up, 2 = down
    float up_avg_ns;
    float down_avg_ns;
    float tof_diff_ns;
    float tof_diff_avg_ns;
    bool timed_out;
    uint32_t freq_hz;
};

namespace Dashboard {
// Builds the full-screen UI under `parent` (call once, after lvgl_port_init).
void begin(lv_obj_t *parent);

// Feeds one measurement cycle into the charts/stat tiles. Call with the
// LVGL port lock already held.
void pushSample(const FlowSample &s);

// Call periodically (lock held) to refresh the link-status indicator/clock
// text even when no new sample has arrived recently.
void tick(bool linked, uint32_t ms_since_last_rx);
}
