#include "max35101.h"

// SPI byte order for a 16-bit register value is assumed MSB-byte-first on the
// wire (standard for this Maxim/ADI TDC family). If bring-up shows configured
// values landing scrambled (e.g. frequency/pulse-count settings not taking
// effect as expected, verified with a scope on TP3/TP6), flip this to 0.
#define MAX35101_SPI_MSB_FIRST_16BIT 1

Max35101::Max35101(uint8_t pin_cs, uint8_t pin_reset, uint8_t pin_int, SPIClass &spi)
  : pin_cs_(pin_cs), pin_reset_(pin_reset), pin_int_(pin_int), spi_(spi),
    spi_settings_(4000000, MSBFIRST, SPI_MODE1) {}

void Max35101::begin() {
  pinMode(pin_cs_, OUTPUT);
  digitalWrite(pin_cs_, HIGH);
  pinMode(pin_reset_, OUTPUT);
  digitalWrite(pin_reset_, HIGH);
  pinMode(pin_int_, INPUT_PULLUP);
  spi_.begin();
}

void Max35101::csLow() { digitalWrite(pin_cs_, LOW); }
void Max35101::csHigh() { digitalWrite(pin_cs_, HIGH); }

bool Max35101::hardwareReset() {
  digitalWrite(pin_reset_, LOW);
  delayMicroseconds(50);
  digitalWrite(pin_reset_, HIGH);
  delayMicroseconds(500); // let the chip's SPI interface come up before we start hammering it

  // interruptStatus() (via readRegister/readRegisterBlock) already opens and
  // closes its own SPI transaction -- wrapping another one around this loop
  // nested beginTransaction()/endTransaction() calls, which the Arduino SPI
  // API does not support.
  //
  // Confirmed by direct register readback: calling applyConfig() right after
  // this function used to leave registers at 0x0000 instead of what was
  // just written, while calling applyConfig() on its own (no preceding
  // reset) worked fine. Root cause: polling interruptStatus() back-to-back
  // with no gap toggles CS thousands of times with no settling time between
  // transactions, which can desync a slow-recovering SPI slave's byte
  // framing -- the write immediately afterward then lands shifted/garbled.
  // A small delay between poll attempts gives the slave time to fully
  // release CS and resync before the next transaction.
  uint32_t start = millis();
  uint16_t status;
  do {
    status = interruptStatus();
    if (status == MAX35101_INT_INVALID) delayMicroseconds(200);
    if (millis() - start > 100) {
      return false;
    }
  } while (status == MAX35101_INT_INVALID);
  return true;
}

void Max35101::sendOpcode(uint8_t opcode) {
  spi_.beginTransaction(spi_settings_);
  csLow();
  spi_.transfer(opcode);
  csHigh();
  spi_.endTransaction();
}

void Max35101::writeRegisterBlock(uint8_t start_reg, const uint16_t *values, uint8_t count) {
  spi_.beginTransaction(spi_settings_);
  csLow();
  spi_.transfer(MAX35101_OP_WRITE_REG(start_reg));
  for (uint8_t i = 0; i < count; i++) {
#if MAX35101_SPI_MSB_FIRST_16BIT
    spi_.transfer((values[i] >> 8) & 0xFF);
    spi_.transfer(values[i] & 0xFF);
#else
    spi_.transfer(values[i] & 0xFF);
    spi_.transfer((values[i] >> 8) & 0xFF);
#endif
  }
  csHigh();
  spi_.endTransaction();
}

void Max35101::readRegisterBlock(uint8_t start_reg, uint16_t *values, uint8_t count) {
  spi_.beginTransaction(spi_settings_);
  csLow();
  spi_.transfer(MAX35101_OP_READ_REG(start_reg));
  for (uint8_t i = 0; i < count; i++) {
#if MAX35101_SPI_MSB_FIRST_16BIT
    uint16_t hi = spi_.transfer(0x00);
    uint16_t lo = spi_.transfer(0x00);
    values[i] = (hi << 8) | lo;
#else
    uint16_t lo = spi_.transfer(0x00);
    uint16_t hi = spi_.transfer(0x00);
    values[i] = (hi << 8) | lo;
#endif
  }
  csHigh();
  spi_.endTransaction();
}

uint16_t Max35101::readRegister(uint8_t reg) {
  uint16_t v;
  readRegisterBlock(reg, &v, 1);
  return v;
}

void Max35101::writeRegister(uint8_t reg, uint16_t value) {
  writeRegisterBlock(reg, &value, 1);
}

uint16_t Max35101::interruptStatus() {
  return readRegister(MAX35101_REG_INTERRUPT_STATUS);
}

void Max35101::powerDownAfe() {
  sendOpcode(MAX35101_OP_LDO_OFF);
}

bool Max35101::waitForCompletion(uint32_t timeout_ms, uint16_t &status_out) {
  // Polls INTERRUPT_STATUS directly over SPI rather than gating on the *INT
  // pin. The register is the authoritative source of truth regardless of
  // *INT's exact polarity/pulse-width behavior -- which we assumed but
  // couldn't confirm against the datasheet (see README) -- so this removes
  // a plausible failure mode where a real result was ready but our pin-edge
  // assumption never caught it, making every cycle look like a comm error.
  uint32_t start = millis();
  while (true) {
    uint16_t status = interruptStatus(); // read-to-clear; each iteration reads exactly once
    if (status != 0 && status != MAX35101_INT_INVALID) {
      status_out = status;
      return true;
    }
    if (millis() - start > timeout_ms) {
      return false;
    }
  }
}

void Max35101::applyConfig(const Max35101Config &cfg) {
  cfg_ = cfg;

  uint16_t tof1 = 0;
  tof1 |= ((uint16_t)cfg.pulse_count & 0xFF) << MAX35101_TOF1_PL_SHIFT;
  tof1 |= ((uint16_t)cfg.drive_divisor & 0x0F) << MAX35101_TOF1_DPL_SHIFT;
  tof1 |= ((uint16_t)cfg.stop_polarity & 0x01) << MAX35101_TOF1_STOP_POL_SHIFT;
  tof1 |= ((uint16_t)cfg.charge_time_code & 0x03) << MAX35101_TOF1_CT_SHIFT;
  writeRegister(MAX35101_REG_TOF1, tof1);

  // T2WV and HIT1WV-HIT6WV select which numbered received "wave" each hit is
  // measured on (NOT a time window), and the datasheet requires them
  // strictly increasing: T2WV < HIT1WV < HIT2WV < ... < HIT6WV. Compute the
  // six hit waves from first_hit_wave/hit_wave_spacing and enforce strictly
  // increasing + clamped to the 6-bit field range ourselves, since an
  // out-of-order write is accepted over SPI and then silently reports
  // invalid (0xFFFF) forever.
  uint8_t hit_wave[6];
  {
    uint16_t w = cfg.first_hit_wave;
    uint16_t spacing = cfg.hit_wave_spacing > 0 ? cfg.hit_wave_spacing : 1;
    for (uint8_t i = 0; i < 6; i++) {
      if (w > 63) w = 63;
      hit_wave[i] = (uint8_t)w;
      w += spacing;
    }
  }
  uint8_t t2wv = cfg.t2_wave;
  if (t2wv >= hit_wave[0]) t2wv = (hit_wave[0] > 0) ? hit_wave[0] - 1 : 0;

  uint8_t stop_field = cfg.stop_hit_count > 0 ? cfg.stop_hit_count - 1 : 0; // STOP_C(c) = c - 1
  uint16_t tof2 = 0;
  tof2 |= ((uint16_t)stop_field & 0x07) << MAX35101_TOF2_STOP_SHIFT;
  tof2 |= ((uint16_t)t2wv & 0x3F) << MAX35101_TOF2_T2WV_SHIFT;
  tof2 |= ((uint16_t)cfg.tof_cycle_code & 0x07) << MAX35101_TOF2_TOF_CYC_SHIFT;
  tof2 |= ((uint16_t)cfg.timeout_code & 0x07) << MAX35101_TOF2_TIMOUT_SHIFT;
  writeRegister(MAX35101_REG_TOF2, tof2);

  writeRegister(MAX35101_REG_EVENT_TIMING_1, 0); // not used: no chip-side TOF_DIFF averaging (host averages instead)

  writeRegister(MAX35101_REG_TOF3, ((uint16_t)hit_wave[0] << 8) | hit_wave[1]);
  writeRegister(MAX35101_REG_TOF4, ((uint16_t)hit_wave[2] << 8) | hit_wave[3]);
  writeRegister(MAX35101_REG_TOF5, ((uint16_t)hit_wave[4] << 8) | hit_wave[5]);

  uint16_t et2 = 0;
  et2 |= (0u) << MAX35101_ET2_TMM_SHIFT; // 1 chip-side cycle per TOF_DIFF call; host repeats bursts itself
  et2 |= ((uint16_t)cfg.precycles & 0x07) << MAX35101_ET2_PRECYC_SHIFT;
  writeRegister(MAX35101_REG_EVENT_TIMING_2, et2);

  uint16_t delay_raw = MAX35101_MDELAY_US_TO_RAW(cfg.measurement_delay_us);
  if (delay_raw < MAX35101_MDELAY_RAW_MIN) delay_raw = MAX35101_MDELAY_RAW_MIN;
  writeRegister(MAX35101_REG_TOF_MEASUREMENT_DELAY, delay_raw);

  // CALIBRATION_AND_CONTROL (0x42), bit 9 = INT_EN: "enables the INT pin.
  // All interrupt sources are wire-ORed to the INT pin" (datasheet Table 20).
  // Our firmware polls INTERRUPT_STATUS directly rather than depending on the
  // physical pin, but this is still correct/expected to have set and costs
  // nothing.
  writeRegister(MAX35101_REG_CALIBRATION_CONTROL, MAX35101_CALCTRL_INT_EN);

  // RESET and INITIALIZE both reload the configuration registers FROM the
  // chip's internal flash, discarding whatever was just written over SPI if
  // flash isn't updated to match first (confirmed empirically -- a freshly
  // written register reverted to an old flash-stored value the moment
  // INITIALIZE was sent). Persist what we just wrote before returning, so
  // the initialize() call every caller makes right after applyConfig()
  // reloads OUR values instead of stale ones. Flash endurance is rated for
  // 20k cycles (datasheet), so doing this on every config change is fine.
  sendOpcode(MAX35101_OP_XFER_TO_FLASH);
  uint32_t start = millis();
  uint16_t status;
  do {
    status = interruptStatus();
    if (millis() - start > 500) break; // give up gracefully; initialize() will still run
    delayMicroseconds(200);
  } while (!(status & MAX35101_INT_FLASH));
  delay(5); // small settle margin after a flash write completes before any further command
}

bool Max35101::initialize(uint32_t timeout_ms) {
  sendOpcode(MAX35101_OP_INITIALIZE);
  uint32_t start = millis();
  while (true) {
    uint16_t status = interruptStatus();
    if (status & MAX35101_INT_INIT) return true;
    if (millis() - start > timeout_ms) return false;
    delayMicroseconds(200);
  }
}

bool Max35101::measureDifferential(Max35101TofResult &out, uint32_t timeout_ms) {
  sendOpcode(MAX35101_OP_TOF_DIFF);

  uint16_t status;
  if (!waitForCompletion(timeout_ms, status)) {
    powerDownAfe(); // force a clean idle state before the next attempt
    return false;
  }
  out.interrupt_status = status;
  out.timed_out = (status & MAX35101_INT_TO) != 0;

  uint16_t raw[MAX35101_TOF_RESULT_BLOCK_LEN];
  readRegisterBlock(MAX35101_REG_WVRUP, raw, MAX35101_TOF_RESULT_BLOCK_LEN);

  out.wave_valid_up = raw[0];
  for (uint8_t i = 0; i < 6; i++) {
    out.hit_up[i].integer = (int16_t)raw[1 + 2 * i];
    out.hit_up[i].fraction = raw[2 + 2 * i];
  }
  out.avg_up.integer = (int16_t)raw[13];
  out.avg_up.fraction = raw[14];

  out.wave_valid_down = raw[15];
  for (uint8_t i = 0; i < 6; i++) {
    out.hit_down[i].integer = (int16_t)raw[16 + 2 * i];
    out.hit_down[i].fraction = raw[17 + 2 * i];
  }
  out.avg_down.integer = (int16_t)raw[28];
  out.avg_down.fraction = raw[29];

  out.tof_diff.integer = (int16_t)raw[30];
  out.tof_diff.fraction = raw[31];
  out.cycle_count = raw[32];
  out.tof_diff_avg.integer = (int16_t)raw[33];
  out.tof_diff_avg.fraction = raw[34];

  powerDownAfe();
  return true;
}

bool Max35101::measureSingleDirection(Max35101Direction dir, Max35101DirResult &out, uint32_t timeout_ms) {
  uint8_t opcode = (dir == Max35101Direction::Up) ? MAX35101_OP_TOF_UP : MAX35101_OP_TOF_DOWN;
  sendOpcode(opcode);

  uint16_t status;
  if (!waitForCompletion(timeout_ms, status)) {
    powerDownAfe();
    return false;
  }
  out.interrupt_status = status;
  out.timed_out = (status & MAX35101_INT_TO) != 0;

  // A lone TOF_UP/TOF_DOWN populates the same 15-register block that half of
  // the TOF_DIFF result occupies -- WVRUP..AVGUPFRAC (0xC4-0xD2) for up,
  // WVRDN..AVGDNFRAC (0xD3-0xE1) for down.
  uint8_t base_reg = (dir == Max35101Direction::Up) ? MAX35101_REG_WVRUP : MAX35101_REG_WVRDN;
  uint16_t raw[15];
  readRegisterBlock(base_reg, raw, 15);

  out.wave_valid = raw[0];
  for (uint8_t i = 0; i < 6; i++) {
    out.hit[i].integer = (int16_t)raw[1 + 2 * i];
    out.hit[i].fraction = raw[2 + 2 * i];
  }
  out.avg.integer = (int16_t)raw[13];
  out.avg.fraction = raw[14];

  powerDownAfe();
  return true;
}
