// LNTF ultrasonic flowmeter firmware -- Teensy 4.1 + MAX35101
//
// Speaks a line-delimited JSON protocol over USB serial to a host app
// (see ../../app/server.py). Each command is one JSON object per line;
// each response/streamed measurement is also one JSON object per line.
//
// Requires the "ArduinoJson" library (Benoit Blanchon) via Library Manager.
//
// Commands (host -> Teensy):
//   {"cmd":"ping"}
//   {"cmd":"configure", "pulse_count":8, "drive_freq_hz":333333,
//    "stop_hit_count":6, "t2_wave":20, "first_hit_wave":24, "hit_wave_spacing":3,
//    "charge_time_us":244, "stop_polarity":"pos", "timeout_us":4096,
//    "precycles":0, "measurement_delay_us":25, "tof_cycle_us":244}
//     -- tof_cycle_us: start-to-start delay between the TOF_UP and TOF_DN
//        legs of a TOF_DIFF measurement only (single-direction TOF_UP/DOWN
//        commands are unaffected). Snaps to the nearest of the chip's 8
//        supported values: 0/122/244/488/732/976/16650/19970 us.
//     -- t2_wave/first_hit_wave/hit_wave_spacing select which numbered
//        received oscillation each hit is measured on (see max35101.h) --
//        NOT time windows. Must satisfy t2_wave < first_hit_wave, and are
//        auto-spaced strictly increasing from there.
//     -- any field may be omitted to keep its current value.
//   {"cmd":"get_config"}
//   {"cmd":"start", "cycles":0, "burst_interval_ms":100, "mode":"diff"}
//     -- cycles:0 means run continuously until "stop"
//     -- mode: "diff" (default, both directions via TOF_DIFF, needed for flow
//        calculation) | "up" | "down" (test-bench mode: only one piezo
//        transmits and only the other receives, nothing round-trips)
//   {"cmd":"stop"}
//   {"cmd":"single", "mode":"diff"}   -- fire exactly one measurement cycle immediately
//   {"cmd":"reset_chip"}
//
// Responses / streamed data (Teensy -> host), one JSON object per line:
//   {"type":"pong", "firmware":"1.0.1-TEST", "chip":"MAX35101"}
//   {"type":"ack", "cmd":"...", "ok":true, ...}
//   {"type":"error", "msg":"..."}
//   {"type":"config", ...}                (full current config)
//   {"type":"status", "running":bool, "seq":N, "cycles_target":N, "mode":"diff"}
//   {"type":"measurement", "seq":N, "t_ms":..., "mode":"diff"|"up"|"down", "timed_out":bool,
//    "wave_valid_up":N, "wave_valid_down":N,          (whichever direction(s) this cycle fired)
//    "up_hits_ns":[...6], "up_avg_ns":..., "up_valid":bool,     (present only if "up" fired)
//    "down_hits_ns":[...6], "down_avg_ns":..., "down_valid":bool, (present only if "down" fired)
//    "tof_diff_ns":..., "tof_diff_avg_ns":..., "cycle_count":N}   (mode "diff" only)
//     -- up_valid/down_valid: physics-based self-consistency check (hit-to-hit
//        spacing must match the configured drive-frequency period), catches a
//        spurious early trigger (locked onto launch-transient noise instead
//        of the real echo) on the very first bad cycle -- independent of the
//        app's statistical outlier filter, which needs a few cycles of
//        history before it can flag anything.
//
// Display link (Teensy -> ESP32-S3-LCD-5 dashboard board), I2C SLAVE on Wire
// (pins 18=SDA/19=SCL), address 0x42, independent of the USB/app.py protocol
// above. The ESP32 dashboard is the I2C *master* and polls this Teensy on a
// timer; there's no "push" -- see FlowLinkPacket below. Wire pins were
// picked because they're free on this board (SPI0/INT/RESET use 10-13/20/21)
// -- they're NOT tied to the ESP32-S3-LCD-5's terminal-block SDA/SCL, which
// is just whichever two wires you physically run between the boards.

#include <ArduinoJson.h>
#include <Wire.h>
#include "max35101.h"

static const uint8_t LINK_I2C_ADDR = 0x42;
static const uint8_t LINK_MAGIC = 0xF1;

// Declared this early so it's visible before Arduino's automatic (and
// somewhat fragile, ctags-based) function-prototype generation needs it --
// otherwise a generated prototype for streamToDisplay() below can land
// above this definition and fail to compile.
enum RunMode { MODE_DIFF, MODE_UP, MODE_DOWN };

// Polled by the ESP32-S3 dashboard over I2C (see lntf_dashboard.ino's
// pollDisplayLink()). Packed, no padding, so both sides agree on layout
// without needing a shared header.
struct __attribute__((packed)) FlowLinkPacket {
  uint8_t magic;      // LINK_MAGIC -- lets the reader sanity-check the transfer
  uint32_t seq;
  uint8_t mode;       // 0 = diff, 1 = up, 2 = down
  float up_avg_ns;
  float down_avg_ns;
  float tof_diff_ns;
  float tof_diff_avg_ns;
  uint8_t timed_out;
  uint32_t freq_hz;
};

static FlowLinkPacket g_linkPacket = {LINK_MAGIC, 0, 0, 0, 0, 0, 0, 0, 0};

void onI2cRequest() {
  Wire.write((const uint8_t *)&g_linkPacket, sizeof(g_linkPacket));
}

// --- Pin assignments, from the board schematic ---
static const uint8_t PIN_CS = 10;
static const uint8_t PIN_RESET = 21;
static const uint8_t PIN_INT = 20;

Max35101 chip(PIN_CS, PIN_RESET, PIN_INT);
Max35101Config cfg; // starts at the struct's defaults (333.3kHz, 8 pulses, etc.)

bool running = false;
uint32_t cycles_target = 0; // 0 = continuous
uint32_t cycles_done = 0;
uint32_t burst_interval_ms = 100;
uint32_t next_burst_at_ms = 0;
uint32_t seq = 0;

RunMode run_mode = MODE_DIFF;

String line_buf;

// --- helpers ---

RunMode modeFromString(const char *s) {
  if (s && strcmp(s, "up") == 0) return MODE_UP;
  if (s && strcmp(s, "down") == 0) return MODE_DOWN;
  return MODE_DIFF;
}

const char *modeToString(RunMode m) {
  switch (m) {
    case MODE_UP: return "up";
    case MODE_DOWN: return "down";
    default: return "diff";
  }
}

uint8_t divisorForFrequency(uint32_t hz) {
  // Only these 15 discrete drive frequencies exist (TOF1.DPL, 4-bit field,
  // freq = 4MHz / 2 / (DPL+1)) -- pick the closest one to what was asked for.
  uint8_t best_code = MAX35101_TOF1_DPL_333KHZ;
  long best_err = -1;
  for (uint8_t code = 1; code <= 15; code++) {
    long f = 2000000L / (code + 1);
    long err = labs((long)hz - f);
    if (best_err < 0 || err < best_err) {
      best_err = err;
      best_code = code;
    }
  }
  return best_code;
}

uint32_t frequencyForDivisor(uint8_t code) {
  return 2000000UL / (code + 1);
}

// Physics-based sanity check, independent of any statistical history: the
// configured HITxWV registers select evenly-spaced waves of the drive
// frequency's own ring-down, so consecutive real hits should be spaced very
// close to hit_wave_spacing periods apart (~3000ns at the default 333kHz/
// spacing-1). Confirmed empirically on real hardware -- a batch of clean
// down-direction reads showed 3011-3025ns spacing (matching the ~3000ns
// theoretical period to within 1%), while a batch corrupted by a spurious
// early trigger (chip locking onto launch-transient noise instead of the
// real echo) showed spacing collapsed to ~0ns (degenerate/identical hits) or
// ~750ns (a quarter of the real period) -- both wildly outside a generous
// tolerance. This catches that failure class on the very first bad cycle,
// unlike the app's statistical outlier filter which needs several cycles of
// history before it can flag anything as anomalous.
bool hitSpacingConsistent(const double hits_ns[6], uint8_t hit_wave_spacing, uint32_t freq_hz) {
  double vals[6];
  uint8_t n = 0;
  for (uint8_t i = 0; i < 6; i++) {
    if (hits_ns[i] != 0.0) vals[n++] = hits_ns[i];
  }
  if (n < 2) return false; // can't confirm a real multi-wave ring-down was tracked

  double diffs[5];
  for (uint8_t i = 0; i < n - 1; i++) diffs[i] = vals[i + 1] - vals[i];
  for (uint8_t i = 1; i < n - 1; i++) {
    double key = diffs[i];
    int8_t j = (int8_t)i - 1;
    while (j >= 0 && diffs[j] > key) { diffs[j + 1] = diffs[j]; j--; }
    diffs[j + 1] = key;
  }
  double median_spacing = diffs[(n - 1) / 2];

  double expected_ns = 1e9 * (double)hit_wave_spacing / (double)freq_hz;
  double tolerance = 0.25; // +-25%: generous vs. the <1% jitter seen on real good data,
                            // far tighter than the 75-100% deviation seen on bad reads
  return fabs(median_spacing - expected_ns) < tolerance * expected_ns;
}

uint8_t codeForChargeTimeUs(uint32_t us) {
  if (us <= 61) return MAX35101_TOF1_CT_61US;
  if (us <= 122) return MAX35101_TOF1_CT_122US;
  if (us <= 244) return MAX35101_TOF1_CT_244US;
  return MAX35101_TOF1_CT_488US;
}
uint32_t chargeTimeUsForCode(uint8_t code) {
  static const uint32_t t[4] = {61, 122, 244, 488};
  return t[code & 0x03];
}

uint8_t codeForTimeoutUs(uint32_t us) {
  static const uint32_t t[8] = {128, 256, 512, 1024, 2048, 4096, 8192, 16384};
  uint8_t best = 0;
  long best_err = -1;
  for (uint8_t i = 0; i < 8; i++) {
    long err = labs((long)us - (long)t[i]);
    if (best_err < 0 || err < best_err) { best_err = err; best = i; }
  }
  return best;
}
uint32_t timeoutUsForCode(uint8_t code) {
  static const uint32_t t[8] = {128, 256, 512, 1024, 2048, 4096, 8192, 16384};
  return t[code & 0x07];
}

// TOF2.TOF_CYC -- start-to-start delay between the TOF_UP and TOF_DN legs of
// a TOF_DIFF measurement (Table 11). See max35101.h for why this matters.
uint8_t codeForTofCycleUs(uint32_t us) {
  static const uint32_t t[8] = {0, 122, 244, 488, 732, 976, 16650, 19970};
  uint8_t best = 0;
  long best_err = -1;
  for (uint8_t i = 0; i < 8; i++) {
    long err = labs((long)us - (long)t[i]);
    if (best_err < 0 || err < best_err) { best_err = err; best = i; }
  }
  return best;
}
uint32_t tofCycleUsForCode(uint8_t code) {
  static const uint32_t t[8] = {0, 122, 244, 488, 732, 976, 16650, 19970};
  return t[code & 0x07];
}

void sendConfigJson(JsonDocument &owner_unused) {
  // owner_unused kept for signature symmetry; we build our own doc here.
  StaticJsonDocument<384> doc;
  doc["type"] = "config";
  doc["pulse_count"] = cfg.pulse_count;
  doc["drive_freq_hz"] = frequencyForDivisor(cfg.drive_divisor);
  doc["charge_time_us"] = chargeTimeUsForCode(cfg.charge_time_code);
  doc["stop_polarity"] = (cfg.stop_polarity == MAX35101_TOF1_STOP_POL_NEG_EDGE) ? "neg" : "pos";
  doc["stop_hit_count"] = cfg.stop_hit_count;
  doc["t2_wave"] = cfg.t2_wave;
  doc["first_hit_wave"] = cfg.first_hit_wave;
  doc["hit_wave_spacing"] = cfg.hit_wave_spacing;
  doc["tof_cycle_us"] = tofCycleUsForCode(cfg.tof_cycle_code);
  doc["timeout_us"] = timeoutUsForCode(cfg.timeout_code);
  doc["precycles"] = cfg.precycles;
  doc["measurement_delay_us"] = cfg.measurement_delay_us;
  doc["burst_interval_ms"] = burst_interval_ms;
  serializeJson(doc, Serial);
  Serial.println();
}

void sendError(const char *msg) {
  StaticJsonDocument<192> doc;
  doc["type"] = "error";
  doc["msg"] = msg;
  serializeJson(doc, Serial);
  Serial.println();
}

void sendStatus() {
  StaticJsonDocument<192> doc;
  doc["type"] = "status";
  doc["running"] = running;
  doc["seq"] = seq;
  doc["cycles_done"] = cycles_done;
  doc["cycles_target"] = cycles_target;
  doc["burst_interval_ms"] = burst_interval_ms;
  doc["mode"] = modeToString(run_mode);
  serializeJson(doc, Serial);
  Serial.println();
}

void applyConfigFromJson(JsonObjectConst obj) {
  if (obj.containsKey("pulse_count")) {
    long v = obj["pulse_count"];
    if (v < MAX35101_TOF1_PL_MIN) v = MAX35101_TOF1_PL_MIN;
    if (v > MAX35101_TOF1_PL_MAX) v = MAX35101_TOF1_PL_MAX;
    cfg.pulse_count = (uint8_t)v;
  }
  if (obj.containsKey("drive_freq_hz")) {
    cfg.drive_divisor = divisorForFrequency(obj["drive_freq_hz"]);
  }
  if (obj.containsKey("charge_time_us")) {
    cfg.charge_time_code = codeForChargeTimeUs(obj["charge_time_us"]);
  }
  if (obj.containsKey("stop_polarity")) {
    const char *s = obj["stop_polarity"];
    cfg.stop_polarity = (s && strcmp(s, "neg") == 0) ? MAX35101_TOF1_STOP_POL_NEG_EDGE
                                                      : MAX35101_TOF1_STOP_POL_POS_EDGE;
  }
  if (obj.containsKey("stop_hit_count")) {
    long v = obj["stop_hit_count"];
    if (v < MAX35101_TOF2_STOP_MIN) v = MAX35101_TOF2_STOP_MIN;
    if (v > MAX35101_TOF2_STOP_MAX) v = MAX35101_TOF2_STOP_MAX;
    cfg.stop_hit_count = (uint8_t)v;
  }
  if (obj.containsKey("t2_wave")) {
    long v = obj["t2_wave"];
    if (v < 1) v = 1;
    if (v > 63) v = 63;
    cfg.t2_wave = (uint8_t)v;
  }
  if (obj.containsKey("first_hit_wave")) {
    long v = obj["first_hit_wave"];
    if (v < 1) v = 1;
    if (v > 63) v = 63;
    cfg.first_hit_wave = (uint8_t)v;
  }
  if (obj.containsKey("hit_wave_spacing")) {
    long v = obj["hit_wave_spacing"];
    if (v < 1) v = 1;
    if (v > 20) v = 20;
    cfg.hit_wave_spacing = (uint8_t)v;
  }
  if (obj.containsKey("timeout_us")) {
    cfg.timeout_code = codeForTimeoutUs(obj["timeout_us"]);
  }
  if (obj.containsKey("tof_cycle_us")) {
    cfg.tof_cycle_code = codeForTofCycleUs(obj["tof_cycle_us"]);
  }
  if (obj.containsKey("precycles")) {
    long v = obj["precycles"];
    if (v < 0) v = 0;
    if (v > 7) v = 7;
    cfg.precycles = (uint8_t)v;
  }
  if (obj.containsKey("measurement_delay_us")) {
    long v = obj["measurement_delay_us"];
    if (v < 25) v = 25;
    cfg.measurement_delay_us = (uint16_t)v;
  }
  if (obj.containsKey("burst_interval_ms")) {
    long v = obj["burst_interval_ms"];
    if (v < 0) v = 0;
    burst_interval_ms = (uint32_t)v;
  }
  chip.applyConfig(cfg);
  chip.initialize(); // mandatory after any configuration change, per datasheet
}

// Updates the packet the ESP32-S3-LCD-5 dashboard reads on its next I2C
// poll. Just a struct write -- the actual transfer happens in onI2cRequest(),
// triggered by the Wire library's I2C ISR whenever the master polls us, so a
// poll landing mid-update could in principle read a torn packet; the magic
// byte plus the dashboard's own sanity checks make that a self-correcting
// glitch on the next poll rather than a real problem for a display-only link.
void streamToDisplay(RunMode mode, bool timed_out, double up_avg_ns, double down_avg_ns,
                      double tof_diff_ns, double tof_diff_avg_ns) {
  g_linkPacket.magic = LINK_MAGIC;
  g_linkPacket.seq = seq;
  g_linkPacket.mode = (uint8_t)mode;
  g_linkPacket.up_avg_ns = (float)up_avg_ns;
  g_linkPacket.down_avg_ns = (float)down_avg_ns;
  g_linkPacket.tof_diff_ns = (float)tof_diff_ns;
  g_linkPacket.tof_diff_avg_ns = (float)tof_diff_avg_ns;
  g_linkPacket.timed_out = timed_out ? 1 : 0;
  g_linkPacket.freq_hz = frequencyForDivisor(cfg.drive_divisor);
}

void runOneCycle(RunMode mode) {
  seq++;

  StaticJsonDocument<768> doc;
  doc["type"] = "measurement";
  doc["seq"] = seq;
  doc["t_ms"] = millis();
  doc["mode"] = modeToString(mode);

  if (mode == MODE_DIFF) {
    Max35101TofResult r;
    bool ok = chip.measureDifferential(r, 200);
    if (!ok) {
      doc["comm_error"] = true;
      doc["timed_out"] = true;
      serializeJson(doc, Serial);
      Serial.println();
      return;
    }

    doc["comm_error"] = false;
    doc["timed_out"] = r.timed_out;
    doc["wave_valid_up"] = r.wave_valid_up;
    doc["wave_valid_down"] = r.wave_valid_down;
    doc["cycle_count"] = r.cycle_count;

    double up_hits_arr[6], down_hits_arr[6];
    JsonArray up_hits = doc.createNestedArray("up_hits_ns");
    JsonArray down_hits = doc.createNestedArray("down_hits_ns");
    for (uint8_t i = 0; i < 6; i++) {
      up_hits_arr[i] = Max35101::hitToSeconds(r.hit_up[i]) * 1e9;
      down_hits_arr[i] = Max35101::hitToSeconds(r.hit_down[i]) * 1e9;
      up_hits.add(up_hits_arr[i]);
      down_hits.add(down_hits_arr[i]);
    }
    double up_avg_ns = Max35101::hitToSeconds(r.avg_up) * 1e9;
    double down_avg_ns = Max35101::hitToSeconds(r.avg_down) * 1e9;
    double tof_diff_ns = Max35101::hitToSeconds(r.tof_diff) * 1e9;
    double tof_diff_avg_ns = Max35101::hitToSeconds(r.tof_diff_avg) * 1e9;
    doc["up_avg_ns"] = up_avg_ns;
    doc["down_avg_ns"] = down_avg_ns;
    doc["tof_diff_ns"] = tof_diff_ns;
    doc["tof_diff_avg_ns"] = tof_diff_avg_ns;
    uint32_t freq_hz = frequencyForDivisor(cfg.drive_divisor);
    doc["up_valid"] = !r.timed_out && hitSpacingConsistent(up_hits_arr, cfg.hit_wave_spacing, freq_hz);
    doc["down_valid"] = !r.timed_out && hitSpacingConsistent(down_hits_arr, cfg.hit_wave_spacing, freq_hz);
    streamToDisplay(mode, r.timed_out, up_avg_ns, down_avg_ns, tof_diff_ns, tof_diff_avg_ns);

  } else {
    // Test-bench mode: only one piezo transmits, only the other receives.
    Max35101Direction dir = (mode == MODE_UP) ? Max35101Direction::Up : Max35101Direction::Down;
    Max35101DirResult r;
    bool ok = chip.measureSingleDirection(dir, r, 200);
    if (!ok) {
      doc["comm_error"] = true;
      doc["timed_out"] = true;
      serializeJson(doc, Serial);
      Serial.println();
      return;
    }

    doc["comm_error"] = false;
    doc["timed_out"] = r.timed_out;

    const char *prefix = (mode == MODE_UP) ? "up" : "down";
    doc[String("wave_valid_") + prefix] = r.wave_valid;
    double hits_arr[6];
    JsonArray hits = doc.createNestedArray(String(prefix) + "_hits_ns");
    for (uint8_t i = 0; i < 6; i++) {
      hits_arr[i] = Max35101::hitToSeconds(r.hit[i]) * 1e9;
      hits.add(hits_arr[i]);
    }
    double avg_ns = Max35101::hitToSeconds(r.avg) * 1e9;
    doc[String(prefix) + "_avg_ns"] = avg_ns;
    uint32_t freq_hz = frequencyForDivisor(cfg.drive_divisor);
    doc[String(prefix) + "_valid"] = !r.timed_out && hitSpacingConsistent(hits_arr, cfg.hit_wave_spacing, freq_hz);
    if (mode == MODE_UP) {
      streamToDisplay(mode, r.timed_out, avg_ns, 0.0, 0.0, 0.0);
    } else {
      streamToDisplay(mode, r.timed_out, 0.0, avg_ns, 0.0, 0.0);
    }
  }

  serializeJson(doc, Serial);
  Serial.println();
}

void handleCommand(const String &json_line) {
  StaticJsonDocument<512> doc;
  DeserializationError err = deserializeJson(doc, json_line);
  if (err) {
    sendError("bad json");
    return;
  }
  const char *cmd = doc["cmd"] | "";

  if (strcmp(cmd, "ping") == 0) {
    StaticJsonDocument<128> resp;
    resp["type"] = "pong";
    resp["firmware"] = "1.0.1-TEST";
    resp["chip"] = "MAX35101";
    serializeJson(resp, Serial);
    Serial.println();

  } else if (strcmp(cmd, "configure") == 0) {
    applyConfigFromJson(doc.as<JsonObjectConst>());
    StaticJsonDocument<64> ack;
    ack["type"] = "ack";
    ack["cmd"] = "configure";
    ack["ok"] = true;
    serializeJson(ack, Serial);
    Serial.println();
    sendConfigJson(doc);

  } else if (strcmp(cmd, "get_config") == 0) {
    sendConfigJson(doc);

  } else if (strcmp(cmd, "start") == 0) {
    run_mode = modeFromString(doc["mode"] | "diff");
    cycles_target = doc["cycles"] | 0;
    if (doc.containsKey("burst_interval_ms")) burst_interval_ms = doc["burst_interval_ms"];
    cycles_done = 0;
    running = true;
    next_burst_at_ms = millis();
    sendStatus();

  } else if (strcmp(cmd, "stop") == 0) {
    running = false;
    sendStatus();

  } else if (strcmp(cmd, "single") == 0) {
    runOneCycle(modeFromString(doc["mode"] | "diff"));

  } else if (strcmp(cmd, "reset_chip") == 0) {
    bool ok = chip.hardwareReset();
    if (ok) { chip.applyConfig(cfg); ok = chip.initialize(); }
    StaticJsonDocument<96> ack;
    ack["type"] = "ack";
    ack["cmd"] = "reset_chip";
    ack["ok"] = ok;
    serializeJson(ack, Serial);
    Serial.println();

  } else if (strcmp(cmd, "send_opcode") == 0) {
    uint8_t opcode = doc["opcode"] | 0;
    chip.sendRawOpcode(opcode);
    StaticJsonDocument<96> ack;
    ack["type"] = "ack";
    ack["cmd"] = "send_opcode";
    ack["opcode"] = opcode;
    ack["ok"] = true;
    serializeJson(ack, Serial);
    Serial.println();

  } else if (strcmp(cmd, "read_reg") == 0) {
    uint8_t reg = doc["reg"] | 0;
    uint16_t value = chip.readRegister(reg);
    StaticJsonDocument<96> resp;
    resp["type"] = "reg";
    resp["reg"] = reg;
    resp["value"] = value;
    serializeJson(resp, Serial);
    Serial.println();

  } else if (strcmp(cmd, "write_reg") == 0) {
    uint8_t reg = doc["reg"] | 0;
    uint16_t value = doc["value"] | 0;
    chip.writeRegister(reg, value);
    StaticJsonDocument<96> ack;
    ack["type"] = "ack";
    ack["cmd"] = "write_reg";
    ack["reg"] = reg;
    ack["value"] = value;
    ack["ok"] = true;
    serializeJson(ack, Serial);
    Serial.println();

  } else {
    sendError("unknown cmd");
  }
}

void setup() {
  Serial.begin(115200);
  Wire.begin(LINK_I2C_ADDR); // display link to the ESP32-S3-LCD-5 dashboard board (pins 18=SDA/19=SCL)
  Wire.onRequest(onI2cRequest);
  chip.begin();
  bool ok = chip.hardwareReset();
  chip.applyConfig(cfg);
  bool init_ok = chip.initialize();

  StaticJsonDocument<192> doc;
  doc["type"] = "info";
  doc["chip"] = "MAX35101";
  doc["firmware"] = "1.0.1-TEST";
  doc["reset_ok"] = ok;
  doc["init_ok"] = init_ok;
  serializeJson(doc, Serial);
  Serial.println();
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      line_buf.trim();
      if (line_buf.length() > 0) handleCommand(line_buf);
      line_buf = "";
    } else if (c != '\r') {
      line_buf += c;
      if (line_buf.length() > 500) line_buf = ""; // guard against garbage/no newline
    }
  }

  if (running) {
    uint32_t now = millis();
    if ((int32_t)(now - next_burst_at_ms) >= 0) {
      runOneCycle(run_mode);
      cycles_done++;
      // Schedule off the previous target time, not "now" -- keeps the burst
      // repetition period locked to burst_interval_ms exactly (good for an
      // oscilloscope's period/edge trigger) instead of drifting by however
      // long this cycle's SPI/timeout handling took. If we fell badly behind
      // (e.g. a long no-echo timeout), resync instead of firing a burst storm
      // to catch up.
      now = millis();
      if ((int32_t)(now - next_burst_at_ms) > (int32_t)burst_interval_ms) {
        next_burst_at_ms = now + burst_interval_ms;
      } else {
        next_burst_at_ms += burst_interval_ms;
      }
      if (cycles_target != 0 && cycles_done >= cycles_target) {
        running = false;
        sendStatus();
      }
    }
  }
}
