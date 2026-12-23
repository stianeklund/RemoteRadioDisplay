# Remote Radio Display

Standalone touchscreen display firmware for Kenwood TS-590SG operation. Connects directly to the radio via UART, parses CAT commands to track radio state, and renders a real-time operating UI with touch controls.

## Supported Hardware

| Board | SoC | Display | Resolution |
|-------|-----|---------|------------|
| Sunton ESP32-8048S050C | ESP32-S3 | 5" RGB parallel IPS | 800x480 |
| Guition JC-ESP32P4-M3 | ESP32-P4 | 5" MIPI-DSI IPS | 1280x720 |

Both boards use 16+ MB flash and PSRAM. The ESP32-P4 board includes an ESP32-C6 coprocessor for WiFi/BLE via `esp_wifi_remote`.

## Features

- **CAT Protocol**: Stateful TS-590SG CAT parser (`main/cat_parser.cpp`) with UART transport.
- **Touchscreen UI**: LVGL-based interface with resolution-independent scaling across both targets.
- **Remote Operation**: WiFi connectivity for antenna control and time synchronization.
- **Antenna Control**: WebSocket-based antenna switch integration with local state caching.
- **GPS/NTP**: Time synchronization via NTP or GPS serial input.
- **System Health**: Heap/stack monitoring, task watchdogs, and CAT activity tracking.

## Screenshots

| Main operating screen | Settings & display |
|---|---|
| ![Main screen](assets/RemoteRadioDisplay_mrOegpQKQ9.png) | ![Display settings](assets/RemoteRadioDisplay_qM2DKpcEiY.png) |
| S/ALC/SWR meters, frequency, mode, VFO and function keys | Categorized settings with display brightness control |

| CAT & Transverter config | Antenna switching |
|---|---|
| ![CAT settings](assets/RemoteRadioDisplay_mhcj4QMzFR.png) | ![Antenna selection](assets/RemoteRadioDisplay_3VG6CJqHG3.png) |
| Transverter offset, CAT polling, and AI mode toggles | One-touch antenna relay switching via WebSocket |

## Prerequisites

- [ESP-IDF](https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/get-started/) v6.1.1 or newer
- Kenwood TS-590SG (or compatible CAT rig) on the CAT UART
- Optional: network access to the antenna controller service

## Quick Start

```bash
# ESP32-S3
idf.py set-target esp32s3
idf.py build
idf.py flash monitor

# ESP32-P4
idf.py set-target esp32p4
python patches/apply_patches.py   # fixes the HX8394 driver for ESP-IDF 6.x
idf.py build
idf.py flash monitor
```

Target-specific configuration is handled automatically via `sdkconfig.defaults.esp32s3` and `sdkconfig.defaults.esp32p4`.

If an `sdkconfig` from before LVGL 9.6 fails to build with "LV_ASSERT_HANDLER_INCLUDE is deprecated", set `CONFIG_LV_ASSERT_HANDLER_INCLUDE=""` in it.

## Display Stability (ESP32-S3)

The panel is refreshed continuously from external PSRAM. If the PSRAM falls behind, the panel receives late data and the picture jumps sideways. Two settings in the project deal with this:

- **Frame buffer position** (`main/gfx/lcd_init.cpp`): the buffer must start 32 bytes into a 64-byte block, with 64-byte DMA bursts. The app allocates it itself because the RGB driver only aligns to 32 bytes, so any change to earlier allocations could move it to a bad position.
- **`CONFIG_LCD_RGB_RESTART_IN_VSYNC=y`**: limits any remaining slip to a single frame.

Measured on ESP-IDF 6.1.1 with LVGL 9.5.0 (LVGL 9.6.1 gave 0 and 110-115) and the menus in constant use, as late frames per 50 seconds (about 1950 frames):

| Start within the 64-byte block | Late frames |
|---|---|
| 32 bytes | 0, 0, 0 |
| 0 bytes | 116, 106, 111 |

An offset of 48 bytes and DMA bursts of 16 or 32 bytes were also bad. These did not solve it: bounce buffers, a 14 MHz pixel clock, and a 32 KB instruction cache. Why the position matters this much is not known.

## Project Structure

```
main/
  cat_parser.cpp/h      # CAT command parser
  cat_polling.cpp/h      # CAT polling engine
  cat_state.cpp/hpp      # Radio state management
  uart.cpp/h             # UART transport
  main.cpp               # Application entry point
  gfx/                   # LCD drivers, LVGL init, touch
  ui/                    # Screens, components, fonts
  radio/                 # Radio state machine
```

## Tests

Unity-based parser tests live in `test/`. Run with:

```bash
idf.py -T test build
```

## License

Released under the [GNU AGPL v3](LICENSE).
