// Minimal MAX35101 driver for Teensy 4.1, using hardware SPI.
//
// Pin mapping below is taken directly from the project schematic
// (lntf-pcb-flowmeter-max.kicad_sch / "Piezo Transducer System.kicad_sch"):
//   Teensy 10 (CS)    -> MAX35101 *CE   (SPI chip-select / enable)
//   Teensy 11 (MOSI)  -> MAX35101 DIN
//   Teensy 12 (MISO)  -> MAX35101 DOUT
//   Teensy 13 (SCK)   -> MAX35101 SCK
//   Teensy 20 (input) <- MAX35101 *INT  (active low, asserted when a result/status is ready)
//   Teensy 21 (output)-> MAX35101 *RST  (active low hardware reset)
//
// LS1 (piezo A) drives on LAUNCH_UP and receives on STOP_DN.
// LS2 (piezo B) drives on LAUNCH_DN and receives on STOP_UP.
// Nothing in the schematic states which piezo is physically upstream vs.
// downstream in the pipe -- that depends on how you install them, and the
// app lets you flip the sign/labelling without touching firmware.

#pragma once
#include <Arduino.h>
#include <SPI.h>
#include "max35101_regs.h"

struct Max35101HitPair {
  int16_t integer;
  uint16_t fraction;
};

struct Max35101TofResult {
  uint16_t wave_valid_up;
  Max35101HitPair hit_up[6];
  Max35101HitPair avg_up;
  uint16_t wave_valid_down;
  Max35101HitPair hit_down[6];
  Max35101HitPair avg_down;
  Max35101HitPair tof_diff;
  uint16_t cycle_count;
  Max35101HitPair tof_diff_avg;
  uint16_t interrupt_status;
  bool timed_out;
};

enum class Max35101Direction : uint8_t { Up, Down };

// Result of firing a single direction only (TOF_UP or TOF_DOWN opcode) --
// used by the test-bench / single-ended mode, where you only have one piezo
// hooked up (or want to isolate one leg of the chain) rather than both.
struct Max35101DirResult {
  uint16_t wave_valid;
  Max35101HitPair hit[6];
  Max35101HitPair avg;
  uint16_t interrupt_status;
  bool timed_out;
};

struct Max35101Config {
  uint8_t pulse_count = 20;             // TOF1.PL, 1-127 transmit pulses per burst
  uint8_t drive_divisor = MAX35101_TOF1_DPL_333KHZ; // TOF1.DPL, pick from MAX35101_TOF1_DPL_* table
  uint8_t charge_time_code = MAX35101_TOF1_CT_244US; // TOF1.CT
  uint8_t stop_polarity = MAX35101_TOF1_STOP_POL_POS_EDGE; // TOF1.STOP_POL
  // TOF2.STOP, 1-6, how many hits to require before considering the
  // measurement complete. Confirmed empirically on real hardware: asking for
  // 6 (waves through 11) intermittently caught the ring-down already decayed
  // below the comparator threshold by the last 1-2 waves, causing the chip
  // to keep counting into random later noise crossings and report
  // multi-millisecond garbage. 4 hits (waves 6-9) was reliable across a 60-
  // cycle batch with zero such spikes; 3 was worse, not better. Retune this
  // per your own transducer's actual ring-down length if you change hardware.
  uint8_t stop_hit_count = 4;
  uint8_t timeout_code = MAX35101_TOF2_TIMOUT_16384US; // TOF2.TIMOUT -- matches confirmed-working test config
  uint8_t precycles = 0;                // EVENT_TIMING_2.PRECYC, 0-7 extra priming pulses before the real burst
  uint16_t measurement_delay_us = 25;   // TOF_MEASUREMENT_DELAY, minimum 25us

  // TOF2.T2WV and TOF3/4/5.HIT1WV-HIT6WV are NOT time windows -- confirmed
  // against the real datasheet (Tables 11-13): they select which numbered
  // received oscillation ("wave") each hit is measured on, counting from
  // the adaptive "early edge detect" trigger, not from burst launch directly.
  // They must be STRICTLY INCREASING (T2WV < HIT1WV < HIT2WV < ...) -- an
  // out-of-order or insufficiently-spaced set is accepted over SPI and then
  // silently returns 0xFFFF (invalid) forever. Defaults below match the
  // datasheet's own worked example (Figure 3: T2=4, HIT1-6=6..11) and are
  // confirmed working on real hardware -- 91-100us measured TOF, repeatable
  // 20/20 in raw testing and stable through the real app pipeline. Retune
  // first_hit_wave if you change the acoustic path length significantly.
  uint8_t t2_wave = 4;
  uint8_t first_hit_wave = 6;
  uint8_t hit_wave_spacing = 1;

  // TOF2.TOF_CYC -- start-to-start delay between the TOF_UP and TOF_DN legs
  // within a single TOF_DIFF measurement. Confirmed empirically on real
  // hardware: the reset default of 0us leaves zero settling time for a
  // transducer that just finished transmitting the UP leg before it's asked
  // to receive the DOWN leg, corrupting TOF_DOWN specifically in TOF_DIFF
  // mode (a standalone TOF_DOWN command is unaffected, since it never
  // follows a same-cycle transmit on that transducer). Pick the shortest
  // setting that still gives clean, repeatable DOWN results -- longer than
  // needed just slows down your measurement rate for no benefit.
  uint8_t tof_cycle_code = MAX35101_TOF2_TOF_CYC_244US;
};

class Max35101 {
public:
  Max35101(uint8_t pin_cs, uint8_t pin_reset, uint8_t pin_int, SPIClass &spi = SPI);

  void begin();
  bool hardwareReset();          // pulses *RST, waits for the chip to come back; returns false on timeout
  void applyConfig(const Max35101Config &cfg);
  const Max35101Config &config() const { return cfg_; }

  // MANDATORY per the datasheet: "The initialize command must be executed
  // after all configuration of the device is complete. This initializes the
  // time-to-digital converter so that TOF and temperature commands can be
  // executed." Without this, TOF_UP/DOWN/DIFF never work, regardless of how
  // correctly everything else is configured. Call after every applyConfig().
  bool initialize(uint32_t timeout_ms = 500);

  // Fires TOF_DIFF (chip runs an upstream burst then a downstream burst back
  // to back using the current config), waits for completion/timeout, and
  // reads back the full result block in one SPI burst. Returns false if the
  // chip never raised an interrupt within timeout_ms (hard firmware safety
  // net, independent of the chip's own TIMOUT setting).
  bool measureDifferential(Max35101TofResult &out, uint32_t timeout_ms = 100);

  // Test-bench mode: fires only TOF_UP or only TOF_DOWN (one piezo transmits,
  // the other receives, nothing happens in the reverse direction) and reads
  // back just that direction's hit-time block.
  bool measureSingleDirection(Max35101Direction dir, Max35101DirResult &out, uint32_t timeout_ms = 100);

  uint16_t readRegister(uint8_t reg);
  void writeRegister(uint8_t reg, uint16_t value);
  uint16_t interruptStatus();

  // Explicitly powers the analog front end (transmit driver + receive AFE)
  // down between measurements. Without this, the chip's own idle/standby
  // handling is what decides when the AFE (including the transmit line)
  // drops back to a defined level -- if you're seeing the TX/LAUNCH pin sit
  // at a high plateau after the last pulse instead of returning to a clean
  // idle level, this is called automatically at the end of every
  // measure*() call (success or timeout) to force a clean state before the
  // next burst.
  void powerDownAfe();

  // Debug/bring-up escape hatch: send any single-byte opcode directly.
  void sendRawOpcode(uint8_t opcode) { sendOpcode(opcode); }

  static double hitToSeconds(const Max35101HitPair &h) {
    return (h.integer + h.fraction / 65536.0) / MAX35101_FREQ_REF_HZ;
  }

private:
  uint8_t pin_cs_, pin_reset_, pin_int_;
  SPIClass &spi_;
  Max35101Config cfg_;
  SPISettings spi_settings_;

  void csLow();
  void csHigh();
  void sendOpcode(uint8_t opcode);
  void writeRegisterBlock(uint8_t start_reg, const uint16_t *values, uint8_t count);
  void readRegisterBlock(uint8_t start_reg, uint16_t *values, uint8_t count);

  // Waits for measurement completion two ways at once: the *INT pin going
  // low, OR a direct SPI read of INTERRUPT_STATUS coming back nonzero. The
  // register read is the authoritative source of truth regardless of
  // whether the *INT pin's polarity/pulse behavior is exactly what we
  // assumed -- so this keeps working even if that assumption is off.
  // Returns false only if truly nothing happened within timeout_ms.
  bool waitForCompletion(uint32_t timeout_ms, uint16_t &status_out);
};
