# lntf_dashboard

Live readout for the LNTF ultrasonic flowmeter (Teensy 4.1 + MAX35101) on a
Waveshare **ESP32-S3-Touch-LCD-5** (800x480), styled to match `~/jarvis/`'s
red + electric-blue cyberpunk look.

Shows: TOF UP, TOF DOWN, **TDIFF** (biggest tile -- it's the number the flow
calculation actually depends on), a live scrolling chart of TDIFF per ping,
ping count, drive frequency, path length, computed flow velocity, and a
link-status indicator.

## 1. Wiring -- I2C (please verify with the boot-time scan before trusting it)

Your board's terminal block only breaks out SDA/SCL, CAN_L/CAN_H, 485_A/485_B,
and isolated DO/DI -- no raw UART -- so the link is I2C. The Teensy is the
I2C *slave* (address `0x42`); the ESP32-S3 dashboard is the *master* and
polls it on a timer. This also means the dashboard works standalone (no
wiring at all) -- it'll just sit at "NO SIGNAL" with placeholder values.

```
Teensy 4.1 pin 18 (SDA)  ----  ESP32-S3 terminal block SDA
Teensy 4.1 pin 19 (SCL)  ----  ESP32-S3 terminal block SCL
Teensy 4.1 GND           ----  ESP32-S3 terminal block GND  (required)
```

Both boards run 3.3V logic, no level shifting needed.

**The one thing I couldn't fully verify:** which ESP32-S3 module GPIOs the
terminal block's SDA/SCL screw terminals are actually wired to. I pulled the
real schematic PDF (not just docs summaries, which kept contradicting
themselves and the board's own known-working touch/expander I2C config) and
found module pins **IO8/IO9** on nets literally named "SDA"/"SCL" with I2C
pull-up resistors -- that's `LINK_SDA`/`LINK_SCL` near the top of
`lntf_dashboard.ino`. But this board's touch panel + CH422G IO expander
*also* use GPIO8 internally (as SDA, paired with GPIO18 as SCL, per
`esp_panel_board_custom_conf.h`) -- so if IO8/IO9 turns out to be a
completely separate bus from the terminal block after all (plausible --
Waveshare wouldn't usually double up the same physical pin for two
electrically distinct buses), or if sharing GPIO8 between our external Wire
bus and the display library's internal one causes a real conflict, the
symptom will show up directly in the boot-time I2C scan.

**How to check, once flashed:** open the Serial Monitor at 115200 baud right
after boot. `setup()` runs `scanI2cBus()` before anything else and prints
every address that responds. With the Teensy wired in and powered, you
should see a device at `0x42`. If you see nothing, or the scan looks flaky/
inconsistent, that's the signal `LINK_SDA`/`LINK_SCL` are the wrong pins --
tell me what the scan printed and I'll help pin down the real ones (a
continuity/multimeter check from the terminal block screws back to the
module, or trying the alternate candidate pins, both work from here).
Worst case if wired wrong: nothing happens, no damage risk.

## 2. Arduino IDE settings

Same board family as `eve_eyes` -- copy its settings:

| Setting | Value |
|---|---|
| Board | ESP32S3 Dev Module (`esp32:esp32:esp32s3`) |
| USB Mode | Hardware CDC and JTAG |
| USB CDC On Boot | Enabled |
| PSRAM | OPI PSRAM |
| Flash Size | 16MB |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |
| Port | whatever `/dev/cu.usbmodem*` it enumerates as |

Verified with `arduino-cli` (FQBN below) -- compiles clean, 29% flash / 8% RAM:

```
esp32:esp32:esp32s3:USBMode=hwcdc,CDCOnBoot=cdc,PSRAM=opi,FlashSize=16M,PartitionScheme=app3M_fat9M_16MB
```

If you're on the `_B` (1024x600) board variant, edit
`esp_panel_board_supported_conf.h` and swap the uncommented
`BOARD_WAVESHARE_ESP32_S3_TOUCH_LCD_5` macro for the `_B` one, same as
`eve_eyes`.

## 3. Flash both boards

- **Teensy**: the firmware change is already in
  `~/lntf-flowmeter-controller/firmware/` (added an I2C slave "display
  link", see the comment block near the top of
  `firmware/src/lntf_flowmeter_firmware.ino`). This is in the *same*
  PlatformIO project already open in your VS Code -- flash it the usual way
  (see the project's tooling notes) whenever you're ready. Fully backward
  compatible with the existing `app.py`/browser UI, which only ever talks
  over the main USB `Serial`.
- **ESP32-S3**: this is a separate Arduino IDE sketch (not part of the VS
  Code/PlatformIO project) -- open `lntf_dashboard.ino` in Arduino IDE with
  the settings above and upload, or ask me to flash it directly via
  `arduino-cli` once the board shows up over USB.

## 4. Files

- `lntf_dashboard.ino` -- board/LVGL init (touch disabled, matching
  `eve_eyes`'s proven init path), the I2C master poll loop, and the
  boot-time bus scan.
- `dashboard_ui.h` / `.cpp` -- the actual LVGL screen: panels, corner-bracket
  HUD styling, stat tiles, sparklines, the big live TDIFF chart.
- `cjk_glyphs.h` -- auto-generated (see the header comment) alpha-only
  bitmaps of a handful of accent tags (流速/脉冲/频率/etc., matching the
  jarvis dashboard's English-label-plus-Chinese-tag convention), recolored
  at runtime so one bitmap serves both the red and blue accents.
- `esp_panel_board_custom_conf.h`, `esp_panel_board_supported_conf.h`,
  `esp_panel_drivers_conf.h`, `esp_utils_conf.h`, `lv_conf.h`,
  `lvgl_v8_port.h/.cpp` -- copied as-is from `eve_eyes` (already validated
  working board bring-up for this exact board).

## 5. Known gaps / easy follow-ups

- **Path length isn't sent by the Teensy** (it never was -- it's a
  browser-UI-only field in the existing app too). It's a compile-time
  constant, `PATH_LENGTH_MM` at the top of `dashboard_ui.cpp` (default
  40.0mm, matching the known-good bench config). Edit and reflash if your
  actual path length differs -- this only affects the on-screen velocity
  number, not the raw TOF/TDIFF readings.
- No outlier rejection on this board (the browser app has a MAD-based
  filter; this dashboard shows raw values). Occasional wild spikes on the
  chart are expected during known mis-trigger cycles, not a display bug.
- Touch is disabled (not needed for a read-only dashboard, and matches the
  GT911 hardware issue noted on the `eve_eyes` unit).
