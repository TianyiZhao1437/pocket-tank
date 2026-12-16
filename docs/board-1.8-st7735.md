# Custom 1.8" ST7735S display build (no touch)

A custom build for a plain ESP32-S3 dev board (N16R8: 8 MB octal PSRAM,
16 MB flash) with an external **1.8" 128x160 ST7735S** SPI TFT module
(8-pin header: `BLK RS RST CS SC DI GND VCC`). No touch, no PMIC, no IMU, no
codec, no RTC.

## Wiring

| LCD module | ESP32-S3 |
|---|---|
| VCC | 3V3 |
| GND | GND |
| BLK | GPIO7 (LEDC PWM backlight) |
| RS (DC) | GPIO9 |
| RST | GPIO8 |
| CS | GPIO10 |
| SC (SCLK) | GPIO12 |
| DI (MOSI) | GPIO11 |

Pins live in `firmware/main/board_pins.h` as `L18_PIN_*`.

## Display port

`firmware/main/display_port_st7735.c` drives the panel with raw 4-wire SPI
(manual CS/DC, no `esp_lcd`):

- init: LCDWiki MSP1803/MSP1804 ST7735S sequence (`0xB1..0xC5`, gamma `0xE0/E1`,
  `0x3A 0x05`, `0x36 0xA0` landscape)
- native panel 128x160 portrait, driven **landscape 160x128** (`MADCTL 0xA0`)
- the tank's 448x368 frame is scaled to **156x128** and centred (2 px black
  bars each side)
- pixel format: RGB565 **MSB first**; the firmware frame is built with
  `PT_FB_SWAP=1`, so the scaler calls `FB_SWAP16()` on source pixels before
  averaging, then sends big-endian bytes
- SPI: 20 MHz, DMA one chunk per 16-row band (5120 bytes), CPU TXDATA for
  commands/parameters; CS held low across the whole frame
- backlight: LEDC PWM on GPIO7 (`display_port_set_brightness`)

The first-run welcome/name pages are skipped in this build
(`main.c`: `CONFIG_POCKET_TANK_DISPLAY_ST7735`) because there is no touch to
tap through them; the tank starts live.

## Build & flash

```bash
. ~/esp/esp-idf/export.sh
cd firmware
IDF_SKIP_CHECK_SUBMODULES=1 idf.py -B build-lcd18 \
  -DSDKCONFIG=build-lcd18/sdkconfig \
  -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.lcd18" build
python -m esptool --chip esp32s3 -p /dev/cu.usbmodem* -b 460800 \
  write_flash --flash_mode dio --flash_size 16MB --flash_freq 80m \
  0x10000 build-lcd18/pocket_tank.bin
# one-time model partition (7.56 MB), if not already there:
python -m esptool --chip esp32s3 -p /dev/cu.usbmodem* -b 460800 \
  write_flash 0x290000 ../model/out/model_q4.bin
```

After an esptool upload the board may stay in download mode if the RTS reset
is not wired on the USB-JTAG port; `esptool --after watchdog_reset read_mac`
resets it into the app.

## Diagnostics

The director console (USB Serial/JTAG, 115200) has:

- `lcdtest 0` — normal tank
- `lcdtest 1` — full-screen solid colour cycle (red, green, blue, white, black)
  to separate display/SPI faults from image/scaling faults

Measured: ~20 fps tank, flush ~29 ms, LLM ~3.5 s / decision (~12 tok/s) on the
ESP32-S3, with the model in the 8 MB `model` partition.
