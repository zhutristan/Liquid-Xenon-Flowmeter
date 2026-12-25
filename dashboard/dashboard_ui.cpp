// Cyberpunk (red + electric-blue, Jarvis-dashboard-matching) live readout
// for the LNTF ultrasonic flowmeter, built entirely out of plain LVGL
// widgets -- no image assets except the small CJK accent tags in
// cjk_glyphs.h (rendered offline from PingFang.ttc, tinted at runtime via
// img_recolor so one bitmap serves both the red and blue accents).
#include "dashboard_ui.h"
#include "cjk_glyphs.h"
#include <math.h>

namespace {

// --- palette (matches ~/jarvis/static/style.css so this and the desktop
// Jarvis dashboard read as the same system) ---
constexpr uint32_t COL_BG     = 0x07040f;
constexpr uint32_t COL_PANEL  = 0x120821;
constexpr uint32_t COL_RED    = 0xff3d5a;
constexpr uint32_t COL_BLUE   = 0x3fa9ff;
constexpr uint32_t COL_GREEN  = 0x4dffb0;
constexpr uint32_t COL_AMBER  = 0xffb84d;
constexpr uint32_t COL_DIM    = 0x6d5a78;
constexpr uint32_t COL_TEXT   = 0xf0e4f2;

// Not transmitted by the Teensy firmware (see lntf_flowmeter_firmware.ino --
// path length only ever lived in the browser app's UI field). Edit this to
// your actual bench/line distance; it only affects the on-screen velocity
// figure, not the raw TOF/TDIFF numbers.
constexpr float PATH_LENGTH_MM = 40.2f; // matches the app's live flow_params.path_length_mm

constexpr uint16_t MAIN_CHART_POINTS = 60;
constexpr uint16_t SPARK_POINTS = 30;

lv_obj_t *s_lblPings, *s_lblFreq, *s_lblPath, *s_lblVelocity;
lv_obj_t *s_lblLinkStatus, *s_lblLinkCaption, *s_dotLink;
lv_obj_t *s_lblMode, *s_lblTimeout;
lv_obj_t *s_lblTofUp, *s_lblTofDown, *s_lblTofDiff;
lv_obj_t *s_chartUp, *s_chartDown, *s_chartMain;
lv_chart_series_t *s_serUp, *s_serDown, *s_serMain;

lv_color_t hex(uint32_t h) { return lv_color_hex(h); }

void addCornerBracket(lv_obj_t *panel, lv_align_t align, lv_border_side_t sides, lv_color_t color) {
    lv_obj_t *b = lv_obj_create(panel);
    lv_obj_remove_style_all(b);
    lv_obj_set_size(b, 10, 10);
    lv_obj_set_style_bg_opa(b, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_color(b, color, 0);
    lv_obj_set_style_border_opa(b, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(b, 2, 0);
    lv_obj_set_style_border_side(b, sides, 0);
    lv_obj_set_style_radius(b, 0, 0);
    lv_obj_clear_flag(b, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_clear_flag(b, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_align(b, align, 0, 0);
}

// A dark, translucent, hairline-bordered panel with glowing corner
// brackets -- the recurring "HUD panel" look throughout the dashboard.
lv_obj_t *makePanel(lv_obj_t *parent, lv_coord_t x, lv_coord_t y, lv_coord_t w, lv_coord_t h,
                     lv_color_t accent) {
    lv_obj_t *p = lv_obj_create(parent);
    lv_obj_remove_style_all(p);
    lv_obj_set_pos(p, x, y);
    lv_obj_set_size(p, w, h);
    lv_obj_set_style_bg_color(p, hex(COL_PANEL), 0);
    lv_obj_set_style_bg_opa(p, 170, 0);
    lv_obj_set_style_border_color(p, accent, 0);
    lv_obj_set_style_border_opa(p, 100, 0);
    lv_obj_set_style_border_width(p, 1, 0);
    lv_obj_set_style_radius(p, 4, 0);
    lv_obj_clear_flag(p, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_clear_flag(p, LV_OBJ_FLAG_CLICKABLE);
    addCornerBracket(p, LV_ALIGN_TOP_LEFT, LV_BORDER_SIDE_TOP | LV_BORDER_SIDE_LEFT, accent);
    addCornerBracket(p, LV_ALIGN_TOP_RIGHT, LV_BORDER_SIDE_TOP | LV_BORDER_SIDE_RIGHT, accent);
    addCornerBracket(p, LV_ALIGN_BOTTOM_LEFT, LV_BORDER_SIDE_BOTTOM | LV_BORDER_SIDE_LEFT, accent);
    addCornerBracket(p, LV_ALIGN_BOTTOM_RIGHT, LV_BORDER_SIDE_BOTTOM | LV_BORDER_SIDE_RIGHT, accent);
    return p;
}

// English label (top-left) + small CJK accent tag (top-right), matching
// the jarvis dashboard's "SYSTEM 系统" style header convention.
void addTileHeader(lv_obj_t *panel, const char *text, const lv_img_dsc_t *cjk, lv_color_t accent) {
    lv_obj_t *lbl = lv_label_create(panel);
    lv_label_set_text(lbl, text);
    lv_obj_set_style_text_font(lbl, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(lbl, hex(COL_DIM), 0);
    lv_obj_set_style_text_letter_space(lbl, 1, 0);
    lv_obj_align(lbl, LV_ALIGN_TOP_LEFT, 10, 6);

    if (cjk) {
        lv_obj_t *img = lv_img_create(panel);
        lv_img_set_src(img, cjk);
        lv_obj_set_style_img_recolor(img, accent, 0);
        lv_obj_set_style_img_recolor_opa(img, 150, 0);
        lv_obj_align(img, LV_ALIGN_TOP_RIGHT, -8, 8);
    }
}

lv_obj_t *addValueLabel(lv_obj_t *panel, const lv_font_t *font, lv_color_t color, lv_coord_t y) {
    lv_obj_t *lbl = lv_label_create(panel);
    lv_label_set_text(lbl, "--");
    lv_obj_set_style_text_font(lbl, font, 0);
    lv_obj_set_style_text_color(lbl, color, 0);
    lv_obj_align(lbl, LV_ALIGN_TOP_LEFT, 10, y);
    return lbl;
}

// A borderless, axis-less scrolling line chart -- used both for the small
// per-tile trend sparklines and the big center "live ping" chart.
lv_chart_series_t *addChart(lv_obj_t *panel, lv_obj_t **chart_out, lv_color_t color,
                             lv_coord_t x, lv_coord_t y, lv_coord_t w, lv_coord_t h,
                             uint16_t points, lv_coord_t line_w) {
    lv_obj_t *chart = lv_chart_create(panel);
    lv_obj_remove_style_all(chart);
    lv_obj_set_pos(chart, x, y);
    lv_obj_set_size(chart, w, h);
    lv_obj_set_style_bg_opa(chart, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(chart, 0, 0);
    lv_obj_set_style_pad_all(chart, 0, 0);
    lv_obj_clear_flag(chart, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_clear_flag(chart, LV_OBJ_FLAG_CLICKABLE);
    lv_chart_set_type(chart, LV_CHART_TYPE_LINE);
    lv_chart_set_point_count(chart, points);
    lv_chart_set_div_line_count(chart, 0, 0);
    lv_chart_set_update_mode(chart, LV_CHART_UPDATE_MODE_SHIFT);
    lv_obj_set_style_size(chart, 0, LV_PART_INDICATOR); // hide point dots
    lv_obj_set_style_line_width(chart, line_w, LV_PART_ITEMS);
    lv_obj_set_style_line_color(chart, color, LV_PART_ITEMS);
    lv_chart_set_axis_tick(chart, LV_CHART_AXIS_PRIMARY_Y, 0, 0, 0, 0, false, 0);
    lv_chart_set_axis_tick(chart, LV_CHART_AXIS_PRIMARY_X, 0, 0, 0, 0, false, 0);
    lv_chart_set_range(chart, LV_CHART_AXIS_PRIMARY_Y, -100, 100);
    lv_chart_series_t *ser = lv_chart_add_series(chart, color, LV_CHART_AXIS_PRIMARY_Y);
    if (chart_out) *chart_out = chart;
    return ser;
}

// Rescale a chart's Y axis to fit whatever's currently in its own series
// buffer (with a little margin) -- keeps every chart legible regardless of
// the absolute units/path-length/config in use, without hardcoding ranges.
void autoscale(lv_obj_t *chart, lv_chart_series_t *ser) {
    lv_chart_t *ch = (lv_chart_t *)chart;
    int32_t lo = INT32_MAX, hi = INT32_MIN;
    for (uint16_t i = 0; i < ch->point_cnt; i++) {
        lv_coord_t v = ser->y_points[i];
        if (v == LV_CHART_POINT_NONE) continue;
        if (v < lo) lo = v;
        if (v > hi) hi = v;
    }
    if (lo == INT32_MAX) return; // no data yet
    if (lo == hi) { lo -= 1; hi += 1; }
    int32_t margin = (hi - lo) / 8 + 1;
    lv_chart_set_range(chart, LV_CHART_AXIS_PRIMARY_Y, lo - margin, hi + margin);
}

void pushClamped(lv_obj_t *chart, lv_chart_series_t *ser, double value) {
    long v = lroundf((float)value);
    if (v > 32000) v = 32000;
    if (v < -32000) v = -32000;
    lv_chart_set_next_value(chart, ser, (lv_coord_t)v);
    autoscale(chart, ser);
}

} // namespace

namespace Dashboard {

void begin(lv_obj_t *parent) {
    lv_obj_set_style_bg_color(parent, hex(COL_BG), 0);
    lv_obj_set_style_bg_opa(parent, LV_OPA_COVER, 0);
    lv_obj_clear_flag(parent, LV_OBJ_FLAG_SCROLLABLE);

    // --- header ---
    lv_obj_t *title = lv_label_create(parent);
    lv_label_set_text(title, "LNTF");
    lv_obj_set_style_text_font(title, &lv_font_montserrat_28, 0);
    lv_obj_set_style_text_color(title, hex(COL_RED), 0);
    lv_obj_set_style_text_letter_space(title, 4, 0);
    lv_obj_align(title, LV_ALIGN_TOP_LEFT, 16, 8);

    lv_obj_t *cjkTitle = lv_img_create(parent);
    lv_img_set_src(cjkTitle, &cjk_title);
    lv_obj_set_style_img_recolor(cjkTitle, hex(COL_BLUE), 0);
    lv_obj_set_style_img_recolor_opa(cjkTitle, 200, 0);
    lv_obj_align(cjkTitle, LV_ALIGN_TOP_LEFT, 90, 16);

    lv_obj_t *subtitle = lv_label_create(parent);
    lv_label_set_text(subtitle, "ULTRASONIC TRANSIT-TIME * MAX35101");
    lv_obj_set_style_text_font(subtitle, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(subtitle, hex(COL_DIM), 0);
    lv_obj_set_style_text_letter_space(subtitle, 2, 0);
    lv_obj_align(subtitle, LV_ALIGN_TOP_RIGHT, -16, 18);

    lv_obj_t *rule = lv_obj_create(parent);
    lv_obj_remove_style_all(rule);
    lv_obj_set_pos(rule, 0, 52);
    lv_obj_set_size(rule, 800, 2);
    lv_obj_set_style_bg_color(rule, hex(COL_RED), 0);
    lv_obj_set_style_bg_grad_color(rule, hex(COL_BLUE), 0);
    lv_obj_set_style_bg_grad_dir(rule, LV_GRAD_DIR_HOR, 0);
    lv_obj_set_style_bg_opa(rule, LV_OPA_COVER, 0);

    // --- left rail: PINGS / FREQ / PATH ---
    lv_obj_t *pPings = makePanel(parent, 0, 64, 150, 118, hex(COL_BLUE));
    addTileHeader(pPings, "PINGS", &cjk_pings, hex(COL_BLUE));
    s_lblPings = addValueLabel(pPings, &lv_font_montserrat_28, hex(COL_TEXT), 40);

    lv_obj_t *pFreq = makePanel(parent, 0, 192, 150, 118, hex(COL_BLUE));
    addTileHeader(pFreq, "FREQ", &cjk_freq, hex(COL_BLUE));
    s_lblFreq = addValueLabel(pFreq, &lv_font_montserrat_22, hex(COL_TEXT), 46);

    lv_obj_t *pPath = makePanel(parent, 0, 320, 150, 118, hex(COL_BLUE));
    addTileHeader(pPath, "PATH d", &cjk_path, hex(COL_BLUE));
    s_lblPath = addValueLabel(pPath, &lv_font_montserrat_22, hex(COL_TEXT), 46);
    {
        lv_obj_t *cap = lv_label_create(pPath);
        lv_label_set_text(cap, "fixed in firmware");
        lv_obj_set_style_text_font(cap, &lv_font_montserrat_12, 0);
        lv_obj_set_style_text_color(cap, hex(COL_DIM), 0);
        lv_obj_align(cap, LV_ALIGN_BOTTOM_LEFT, 10, -8);
    }

    // --- right rail: VELOCITY / LINK / MODE ---
    lv_obj_t *pVel = makePanel(parent, 650, 64, 150, 118, hex(COL_GREEN));
    addTileHeader(pVel, "FLOW VEL", &cjk_velocity, hex(COL_GREEN));
    s_lblVelocity = addValueLabel(pVel, &lv_font_montserrat_20, hex(COL_GREEN), 46);

    lv_obj_t *pLink = makePanel(parent, 650, 192, 150, 118, hex(COL_DIM));
    addTileHeader(pLink, "LINK", &cjk_link, hex(COL_DIM));
    s_dotLink = lv_obj_create(pLink);
    lv_obj_remove_style_all(s_dotLink);
    lv_obj_set_size(s_dotLink, 10, 10);
    lv_obj_set_style_radius(s_dotLink, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(s_dotLink, hex(COL_DIM), 0);
    lv_obj_set_style_bg_opa(s_dotLink, LV_OPA_COVER, 0);
    lv_obj_align(s_dotLink, LV_ALIGN_TOP_LEFT, 10, 38);
    s_lblLinkStatus = lv_label_create(pLink);
    lv_label_set_text(s_lblLinkStatus, "NO SIGNAL");
    lv_obj_set_style_text_font(s_lblLinkStatus, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(s_lblLinkStatus, hex(COL_DIM), 0);
    lv_obj_align(s_lblLinkStatus, LV_ALIGN_TOP_LEFT, 26, 36);
    s_lblLinkCaption = lv_label_create(pLink);
    lv_label_set_text(s_lblLinkCaption, "waiting for UART...");
    lv_obj_set_style_text_font(s_lblLinkCaption, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(s_lblLinkCaption, hex(COL_DIM), 0);
    lv_obj_align(s_lblLinkCaption, LV_ALIGN_TOP_LEFT, 10, 62);

    lv_obj_t *pMode = makePanel(parent, 650, 320, 150, 118, hex(COL_AMBER));
    addTileHeader(pMode, "MODE", &cjk_tdiff, hex(COL_AMBER));
    s_lblMode = addValueLabel(pMode, &lv_font_montserrat_22, hex(COL_AMBER), 40);
    s_lblTimeout = lv_label_create(pMode);
    lv_label_set_text(s_lblTimeout, "OK");
    lv_obj_set_style_text_font(s_lblTimeout, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_lblTimeout, hex(COL_GREEN), 0);
    lv_obj_align(s_lblTimeout, LV_ALIGN_BOTTOM_LEFT, 10, -8);

    // --- center: TOF UP / TOF DOWN, hero TDIFF, live ping chart ---
    lv_obj_t *pUp = makePanel(parent, 160, 64, 240, 118, hex(COL_BLUE));
    addTileHeader(pUp, "TOF UP", &cjk_up, hex(COL_BLUE));
    s_lblTofUp = addValueLabel(pUp, &lv_font_montserrat_24, hex(COL_BLUE), 32);
    s_serUp = addChart(pUp, &s_chartUp, hex(COL_BLUE), 10, 74, 220, 34, SPARK_POINTS, 2);

    lv_obj_t *pDown = makePanel(parent, 410, 64, 240, 118, hex(COL_BLUE));
    addTileHeader(pDown, "TOF DOWN", &cjk_down, hex(COL_BLUE));
    s_lblTofDown = addValueLabel(pDown, &lv_font_montserrat_24, hex(COL_BLUE), 32);
    s_serDown = addChart(pDown, &s_chartDown, hex(COL_BLUE), 10, 74, 220, 34, SPARK_POINTS, 2);

    lv_obj_t *pDiff = makePanel(parent, 160, 184, 490, 100, hex(COL_RED));
    addTileHeader(pDiff, "TDIFF -- MOST IMPORTANT", &cjk_tdiff, hex(COL_RED));
    s_lblTofDiff = addValueLabel(pDiff, &lv_font_montserrat_48, hex(COL_RED), 30);
    {
        lv_obj_t *unit = lv_label_create(pDiff);
        lv_label_set_text(unit, "ns  (t_up - t_down)");
        lv_obj_set_style_text_font(unit, &lv_font_montserrat_14, 0);
        lv_obj_set_style_text_color(unit, hex(COL_DIM), 0);
        lv_obj_align(unit, LV_ALIGN_BOTTOM_LEFT, 12, -10);
    }

    lv_obj_t *pChart = makePanel(parent, 160, 296, 490, 172, hex(COL_RED));
    addTileHeader(pChart, "LIVE PING -- TDIFF (ns)", &cjk_title, hex(COL_RED));
    s_serMain = addChart(pChart, &s_chartMain, hex(COL_RED), 10, 30, 470, 130, MAIN_CHART_POINTS, 3);

    // Path length is fixed at compile time (see PATH_LENGTH_MM above).
    lv_label_set_text_fmt(s_lblPath, "%.2f mm", PATH_LENGTH_MM);
}

void pushSample(const FlowSample &s) {
    lv_label_set_text_fmt(s_lblPings, "%lu", (unsigned long)s.seq);

    if (s.freq_hz > 0) {
        lv_label_set_text_fmt(s_lblFreq, "%.1f kHz", s.freq_hz / 1000.0);
    }

    const char *modeStr = (s.mode == 1) ? "UP" : (s.mode == 2) ? "DOWN" : "DIFF";
    lv_label_set_text(s_lblMode, modeStr);
    if (s.timed_out) {
        lv_label_set_text(s_lblTimeout, "TIMEOUT");
        lv_obj_set_style_text_color(s_lblTimeout, hex(COL_RED), 0);
    } else {
        lv_label_set_text(s_lblTimeout, "OK");
        lv_obj_set_style_text_color(s_lblTimeout, hex(COL_GREEN), 0);
    }

    if (s.mode == 0 || s.mode == 1) {
        lv_label_set_text_fmt(s_lblTofUp, "%.3f us", s.up_avg_ns / 1000.0);
        pushClamped(s_chartUp, s_serUp, s.up_avg_ns / 10.0); // 0.01us units
    }
    if (s.mode == 0 || s.mode == 2) {
        lv_label_set_text_fmt(s_lblTofDown, "%.3f us", s.down_avg_ns / 1000.0);
        pushClamped(s_chartDown, s_serDown, s.down_avg_ns / 10.0);
    }

    if (s.mode == 0) {
        lv_label_set_text_fmt(s_lblTofDiff, "%.2f", s.tof_diff_avg_ns);
        pushClamped(s_chartMain, s_serMain, s.tof_diff_avg_ns);

        // Vf = d * (t_up - t_down) / (2 * t_up * t_down), converted to mm/s.
        if (s.up_avg_ns > 0 && s.down_avg_ns > 0) {
            double t_up = s.up_avg_ns * 1e-9;
            double t_down = s.down_avg_ns * 1e-9;
            double d_m = PATH_LENGTH_MM / 1000.0;
            double v_mps = d_m * (t_up - t_down) / (2.0 * t_up * t_down);
            lv_label_set_text_fmt(s_lblVelocity, "%.3f mm/s", v_mps * 1000.0);
        }
    }
}

void tick(bool linked, uint32_t ms_since_last_rx) {
    if (linked) {
        lv_obj_set_style_bg_color(s_dotLink, hex(COL_GREEN), 0);
        lv_obj_set_style_text_color(s_lblLinkStatus, hex(COL_GREEN), 0);
        lv_label_set_text(s_lblLinkStatus, "LINKED");
        lv_label_set_text_fmt(s_lblLinkCaption, "%lums since last ping", (unsigned long)ms_since_last_rx);
    } else {
        lv_obj_set_style_bg_color(s_dotLink, hex(COL_RED), 0);
        lv_obj_set_style_text_color(s_lblLinkStatus, hex(COL_RED), 0);
        lv_label_set_text(s_lblLinkStatus, "NO SIGNAL");
        lv_label_set_text(s_lblLinkCaption, "check UART wiring");
    }
}

} // namespace Dashboard
