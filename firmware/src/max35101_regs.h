// MAX35101 register / opcode / bit-field map.
//
// Source: ported from Analog Devices' official open-source MAX3510x driver
// (github.com/analogdevicesinc/maxim-ic-flow-max3510x, max3510x.h / max3510x_regs.h),
// which covers the MAX35101/35102/35103/35104 family on the same silicon core.
// Cross-checked against this board's schematic (Y1 = 4MHz XIN crystal, which is
// exactly the FREQ_REF the ADI driver assumes for time conversion).
//
// NOT independently verified against the printed MAX35101 datasheet (PDF fetch
// was not available while writing this) for two specific details, flagged again
// at point of use in max35101.cpp:
//   1. Whether a 16-bit register value is clocked out MSB-byte-first or
//      LSB-byte-first after the opcode byte.
//   2. Whether TOF1.PL (pulse-length field) equals the pulse count directly,
//      or count-1.
// Both are easy to confirm empirically with a scope on TP3/TP6 (LAUNCH_UP/DN)
// during bring-up -- see firmware README.

#pragma once
#include <stdint.h>

// ---------------------------------------------------------------------------
// Command opcodes (sent as the first SPI byte in place of a register address)
// ---------------------------------------------------------------------------
#define MAX35101_OP_TOF_UP              0x00
#define MAX35101_OP_TOF_DOWN            0x01
#define MAX35101_OP_TOF_DIFF            0x02
#define MAX35101_OP_TEMPERATURE         0x03
#define MAX35101_OP_RESET               0x04
#define MAX35101_OP_INITIALIZE          0x05
// Confirmed against the real datasheet: 0x06 is "Transfer Configuration to
// Flash", NOT bandpass calibrate (that was a mislabeling inherited from a
// different chip family's driver). This command persists the current
// configuration registers to the chip's internal flash -- and RESET/
// INITIALIZE reload configuration FROM that flash, silently discarding any
// SPI writes made since the last transfer. Confirmed empirically: sending
// this with a stale register value loaded, then INITIALIZE, reverted a
// freshly-written register back to the old flash-stored value.
#define MAX35101_OP_XFER_TO_FLASH       0x06
#define MAX35101_OP_EVTMG1              0x07
#define MAX35101_OP_EVTMG2              0x08
#define MAX35101_OP_EVTMG3              0x09
#define MAX35101_OP_HALT                0x0A
#define MAX35101_OP_LDO_TIMED           0x0B
#define MAX35101_OP_LDO_ON              0x0C
#define MAX35101_OP_LDO_OFF             0x0D
#define MAX35101_OP_CALIBRATE           0x0E

#define MAX35101_OP_READ_REG(r)  (0x80 | (r))
#define MAX35101_OP_WRITE_REG(r) (r)

// ---------------------------------------------------------------------------
// Configuration registers (16-bit, write side 0x38-0x43)
// ---------------------------------------------------------------------------
#define MAX35101_REG_TOF1                  0x38  // pulse count / drive frequency / charge time
#define MAX35101_REG_TOF2                  0x39  // stop-hit count / hit window / cycle / timeout
#define MAX35101_REG_TOF3                  0x3A  // hit1/hit2 windows
#define MAX35101_REG_TOF4                  0x3B  // hit3/hit4 windows
#define MAX35101_REG_TOF5                  0x3C  // hit5/hit6 windows
#define MAX35101_REG_TOF6                  0x3D  // calibration offset (up)
#define MAX35101_REG_TOF7                  0x3E  // calibration offset (down)
#define MAX35101_REG_EVENT_TIMING_1        0x3F
#define MAX35101_REG_EVENT_TIMING_2        0x40  // pre-cycle count / avg-cycle multiplier
#define MAX35101_REG_TOF_MEASUREMENT_DELAY 0x41
#define MAX35101_REG_CALIBRATION_CONTROL   0x42
#define MAX35101_REG_RTC                   0x43

// CALIBRATION_AND_CONTROL (0x42) bits, per datasheet Table 20.
#define MAX35101_CALCTRL_CMP_EN  (1u << 11) // CMP_OUT/UP_DN debug pin enable (not the internal comparator)
#define MAX35101_CALCTRL_CMP_SEL (1u << 10)
#define MAX35101_CALCTRL_INT_EN  (1u << 9)  // enables the physical INT pin

// ---------------------------------------------------------------------------
// Result / status registers (read side 0xC4-0xFE), one contiguous block per
// TOF_DIFF measurement -- WVRUP..TOF_DIFF_AVGFRAC can be read in one SPI burst.
// ---------------------------------------------------------------------------
#define MAX35101_REG_WVRUP        0xC4  // up-direction wave-valid bitmask (which hits fired)
#define MAX35101_REG_HIT1UPINT    0xC5
#define MAX35101_REG_HIT1UPFRAC   0xC6
#define MAX35101_REG_HIT2UPINT    0xC7
#define MAX35101_REG_HIT2UPFRAC   0xC8
#define MAX35101_REG_HIT3UPINT    0xC9
#define MAX35101_REG_HIT3UPFRAC   0xCA
#define MAX35101_REG_HIT4UPINT    0xCB
#define MAX35101_REG_HIT4UPFRAC   0xCC
#define MAX35101_REG_HIT5UPINT    0xCD
#define MAX35101_REG_HIT5UPFRAC   0xCE
#define MAX35101_REG_HIT6UPINT    0xCF
#define MAX35101_REG_HIT6UPFRAC   0xD0
#define MAX35101_REG_AVGUPINT     0xD1
#define MAX35101_REG_AVGUPFRAC    0xD2
#define MAX35101_REG_WVRDN        0xD3  // down-direction wave-valid bitmask
#define MAX35101_REG_HIT1DNINT    0xD4
#define MAX35101_REG_HIT1DNFRAC   0xD5
#define MAX35101_REG_HIT2DNINT    0xD6
#define MAX35101_REG_HIT2DNFRAC   0xD7
#define MAX35101_REG_HIT3DNINT    0xD8
#define MAX35101_REG_HIT3DNFRAC   0xD9
#define MAX35101_REG_HIT4DNINT    0xDA
#define MAX35101_REG_HIT4DNFRAC   0xDB
#define MAX35101_REG_HIT5DNINT    0xDC
#define MAX35101_REG_HIT5DNFRAC   0xDD
#define MAX35101_REG_HIT6DNINT    0xDE
#define MAX35101_REG_HIT6DNFRAC   0xDF
#define MAX35101_REG_AVGDNINT     0xE0
#define MAX35101_REG_AVGDNFRAC    0xE1
#define MAX35101_REG_TOF_DIFFINT      0xE2
#define MAX35101_REG_TOF_DIFFFRAC     0xE3
#define MAX35101_REG_TOF_CYCLE_COUNT  0xE4
#define MAX35101_REG_TOF_DIFF_AVGINT  0xE5
#define MAX35101_REG_TOF_DIFF_AVGFRAC 0xE6

#define MAX35101_REG_INTERRUPT_STATUS 0xFE

// Number of 16-bit registers from WVRUP through TOF_DIFF_AVGFRAC, inclusive.
#define MAX35101_TOF_RESULT_BLOCK_LEN (MAX35101_REG_TOF_DIFF_AVGFRAC - MAX35101_REG_WVRUP + 1)

// ---------------------------------------------------------------------------
// INTERRUPT_STATUS bits
// ---------------------------------------------------------------------------
#define MAX35101_INT_TO         (1u << 15)  // timeout: no echo detected
#define MAX35101_INT_AF         (1u << 14)
#define MAX35101_INT_TOF        (1u << 12)  // TOF measurement complete
#define MAX35101_INT_TE         (1u << 11)
#define MAX35101_INT_LDO        (1u << 10)
#define MAX35101_INT_TOF_EVTMG  (1u << 9)
#define MAX35101_INT_TEMP_EVTMG (1u << 8)
#define MAX35101_INT_FLASH      (1u << 7)
#define MAX35101_INT_CAL        (1u << 6)
#define MAX35101_INT_HALT       (1u << 5)
#define MAX35101_INT_CSWI       (1u << 4)
#define MAX35101_INT_INIT       (1u << 3)
#define MAX35101_INT_POR        (1u << 2)
#define MAX35101_INT_INVALID    0xFFFFu     // chip still resetting / SPI not ready

// ---------------------------------------------------------------------------
// TOF1 (0x38) bit-field: transmit pulse count + drive frequency + AFE charge time
// ---------------------------------------------------------------------------
#define MAX35101_TOF1_PL_SHIFT   8
#define MAX35101_TOF1_PL_WIDTH   8
#define MAX35101_TOF1_PL_MIN     0
#define MAX35101_TOF1_PL_MAX     127

#define MAX35101_TOF1_DPL_SHIFT  4
#define MAX35101_TOF1_DPL_WIDTH  4
// DPL field value -> drive frequency = 4MHz / 2 / (DPL_value + 1)
#define MAX35101_TOF1_DPL_1000KHZ 1
#define MAX35101_TOF1_DPL_666KHZ  2
#define MAX35101_TOF1_DPL_500KHZ  3
#define MAX35101_TOF1_DPL_400KHZ  4
#define MAX35101_TOF1_DPL_333KHZ  5   // 4,000,000 / 2 / 6 = 333,333.3 Hz -- default, matches request
#define MAX35101_TOF1_DPL_286KHZ  6
#define MAX35101_TOF1_DPL_250KHZ  7
#define MAX35101_TOF1_DPL_222KHZ  8
#define MAX35101_TOF1_DPL_200KHZ  9
#define MAX35101_TOF1_DPL_182KHZ  10
#define MAX35101_TOF1_DPL_167KHZ  11
#define MAX35101_TOF1_DPL_153KHZ  12
#define MAX35101_TOF1_DPL_143KHZ  13
#define MAX35101_TOF1_DPL_133KHZ  14
#define MAX35101_TOF1_DPL_125KHZ  15

#define MAX35101_TOF1_STOP_POL_SHIFT 3
#define MAX35101_TOF1_STOP_POL_WIDTH 1
#define MAX35101_TOF1_STOP_POL_POS_EDGE 0
#define MAX35101_TOF1_STOP_POL_NEG_EDGE 1

#define MAX35101_TOF1_CT_SHIFT 0
#define MAX35101_TOF1_CT_WIDTH 2
#define MAX35101_TOF1_CT_61US  0
#define MAX35101_TOF1_CT_122US 1
#define MAX35101_TOF1_CT_244US 2
#define MAX35101_TOF1_CT_488US 3

// ---------------------------------------------------------------------------
// TOF2 (0x39) bit-field: stop-hit count, hit window, cycle period, timeout
// ---------------------------------------------------------------------------
#define MAX35101_TOF2_STOP_SHIFT  13
#define MAX35101_TOF2_STOP_WIDTH  3
#define MAX35101_TOF2_STOP_MIN    1
#define MAX35101_TOF2_STOP_MAX    6

#define MAX35101_TOF2_T2WV_SHIFT  7
#define MAX35101_TOF2_T2WV_WIDTH  6
#define MAX35101_TOF2_T2WV_MIN    2
#define MAX35101_TOF2_T2WV_MAX    63

// TOF_CYC[2:0]: start-to-start delay between the TOF_UP and TOF_DN legs of a
// TOF_DIFF command (Table 11) -- NOT "internal auto-repeat" as an earlier
// comment here assumed. Confirmed empirically on real hardware: leaving this
// at 0us (the reset default) gave clean, stable results when firing TOF_DOWN
// standalone, but wildly unstable/inflated TOF_DOWN readings when firing
// TOF_DIFF -- because the downstream-in-DOWN-mode transducer had JUST been
// the upstream transmitter moments earlier in the same cycle, and its own
// residual ring-down hadn't settled by the time DOWN started listening.
#define MAX35101_TOF2_TOF_CYC_SHIFT 4
#define MAX35101_TOF2_TOF_CYC_WIDTH 3
#define MAX35101_TOF2_TOF_CYC_0US     0
#define MAX35101_TOF2_TOF_CYC_122US   1
#define MAX35101_TOF2_TOF_CYC_244US   2
#define MAX35101_TOF2_TOF_CYC_488US   3
#define MAX35101_TOF2_TOF_CYC_732US   4
#define MAX35101_TOF2_TOF_CYC_976US   5
#define MAX35101_TOF2_TOF_CYC_16650US 6  // also powers down the 4MHz osc between legs
#define MAX35101_TOF2_TOF_CYC_19970US 7  // also powers down the 4MHz osc between legs

#define MAX35101_TOF2_TIMOUT_SHIFT 0
#define MAX35101_TOF2_TIMOUT_WIDTH 3
#define MAX35101_TOF2_TIMOUT_128US   0
#define MAX35101_TOF2_TIMOUT_256US   1
#define MAX35101_TOF2_TIMOUT_512US   2
#define MAX35101_TOF2_TIMOUT_1024US  3
#define MAX35101_TOF2_TIMOUT_2048US  4
#define MAX35101_TOF2_TIMOUT_4096US  5
#define MAX35101_TOF2_TIMOUT_8192US  6
#define MAX35101_TOF2_TIMOUT_16384US 7

// ---------------------------------------------------------------------------
// EVENT_TIMING_2 (0x40): pre-drive cycles + chip-internal averaging multiplier
// ---------------------------------------------------------------------------
#define MAX35101_ET2_TMM_SHIFT  11
#define MAX35101_ET2_TMM_WIDTH  5

#define MAX35101_ET2_PRECYC_SHIFT 2
#define MAX35101_ET2_PRECYC_WIDTH 3

// ---------------------------------------------------------------------------
// TOF_MEASUREMENT_DELAY (0x41): 16-bit delay, LSB = 0.25us
// ---------------------------------------------------------------------------
#define MAX35101_MDELAY_US_TO_RAW(us) ((uint16_t)(4.0 * (us)))
#define MAX35101_MDELAY_RAW_MIN 100   // = 25us

// ---------------------------------------------------------------------------
// Timing-conversion constant. Confirmed against the ADI driver source: a raw
// hit register value is (integer * 65536 + fraction) ticks, and
//   time_seconds = raw_ticks / (FREQ_REF * 65536)
// with FREQ_REF the XIN crystal frequency the chip is clocked from. This
// board's Y1 crystal is 4MHz, matching the driver's assumed default exactly.
// -> time_seconds = (integer + fraction/65536.0) / 4,000,000.0
//    == (integer + fraction/65536.0) * 250 ns
// This is the *nominal* crystal frequency; it does not correct for crystal
// ppm error. The chip has a CALIBRATE opcode + CALIBRATIONINT/FRAC registers
// for measuring the true oscillator ratio if you need better absolute
// accuracy later -- not implemented in this firmware yet.
#define MAX35101_FREQ_REF_HZ 4000000.0
