# ESP32 LogicAnalyzer

![Status](https://img.shields.io/badge/Status-In%20Development-yellow)
![License](https://img.shields.io/badge/License-GPL%203.0-blue)

A 16-channel [SUMP](http://dangerousprototypes.com/docs/The_Logic_Sniffer%27s_extended_SUMP_protocol) logic analyzer for PulseView. Supports the classic ESP32 and, experimentally, the ESP32-S3 DevKitC-1.

Looking for the last stable version for the **classic ESP32 only**, before ESP32-S3 support was added? See [v1.0.0](https://github.com/lmcapacho/ESP32_LogicAnalyzer/releases/tag/v1.0.0) or [download the source ZIP](https://github.com/lmcapacho/ESP32_LogicAnalyzer/archive/refs/tags/v1.0.0.zip).

<img src="/docs/images/ESP32_LogicAnalyzer_in_PulseView.png" alt="PulseView" style="width: 80%;" />

## Specifications

| Feature | ESP32 Dev Module | ESP32-S3 DevKitC-1 |
|---|---|---|
| Support | Stable | **Experimental** |
| PlatformIO environment | `esp32dev` | `esp32s3` |
| Capture hardware | I2S DMA | LCD_CAM + GDMA |
| Channels | 16 | 16 |
| Sampling rate | Up to 20 MHz | Up to 20 MHz (see below) |
| Sample depth | 64,000 | 64,000 |
| RLE and level triggers | Yes | Yes |
| PulseView port | UART0, 921600 8N1 | Native USB, 3000000 8N1 |
| Clock jumper | GPIO22 to GPIO23 | None |

**ESP32-S3 limits:** A single-channel level trigger on CH0 was tested at
20 MHz with 10,000 samples. Long captures, multichannel triggers and RLE
at that rate have not been stress-tested. Start at 1 MHz. The S3 uses a
circular DMA buffer while waiting for a stage A level match. All masked
bits must match in the same sample. Capture Ratio sets the pre-trigger
position. This is a finite capture, not continuous USB streaming.

### Supported Environments

| Environment    | Status | Details                                 |
|----------------|--------|-----------------------------------------|
| PlatformIO     | ✅     | Tested with `platform-espressif32@6.11.0` |
| Arduino IDE / CLI | ESP32 only | Classic ESP32 compiled with Arduino CLI and Arduino-ESP32 3.3.12. Use PlatformIO for S3. |

### Under Development

- WROOVER modules support **2M** samples but only up to **2 MHz** due to bandwidth limits on PSRAM access.
- Analog input support.

## Quick Start Guide

### Environments

#### PlatformIO

1. Install [PlatformIO](https://platformio.org/) in VS Code.
2. Open the project folder in PlatformIO.
3. Build the project and flash it to your ESP32.

From the repository root, choose one target. Omit `-t upload` and
`--upload-port` to compile only. Port names are examples; check yours
with `pio device list`.

```bash
# Classic ESP32
pio run -e esp32dev -t upload --upload-port /dev/ttyUSB0

# ESP32-S3 DevKitC-1: use the USB-to-UART connector to flash
pio run -e esp32s3 -t upload --upload-port /dev/ttyACM0
```

For the S3, use the **native USB** connector for PulseView after flashing.
The UART connection is not needed for acquisition. Debug output is off
by default. The firmware does not drive GPIO47. Use an external 3.3 V logic signal.

If Python dependencies fail to
install on your host, use an isolated PlatformIO environment (tested with
Core 6.2.0 and Python 3.12.3) or Arduino CLI. PulseView does not need
PlatformIO or a Python helper to communicate with the firmware.

#### Arduino CLI (classic ESP32)

With Arduino CLI installed, run from the repository root. Replace
`/dev/ttyUSB0` with your board's port.

```bash
arduino-cli core update-index --additional-urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli core install esp32:esp32@3.3.12 --additional-urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli compile --fqbn esp32:esp32:esp32:DebugLevel=none ESP32_LogicAnalyzer
arduino-cli upload -p /dev/ttyUSB0 --fqbn esp32:esp32:esp32:DebugLevel=none ESP32_LogicAnalyzer
```

#### Arduino IDE (classic ESP32)

1. Install the **ESP32 board support** via the Boards Manager (`esp32 by Espressif Systems`).
2. Open the sketch in `ESP32_LogicAnalyzer/ESP32_LogicAnalyzer.ino`.
3. Select the board you're using (e.g. `ESP32 Dev Module`).
4. Use ESP32 Arduino core version `3.3.12`.
5. Click **Upload**.

**Important:** If you're using UART0 for OLS communication, set **Core Debug Level = None** in the Arduino IDE before compiling, especially for captures above 10 MHz.

### PulseView

Close any monitor using the capture port. Choose the command for your board:
```bash
# Classic ESP32: connect GPIO22 to GPIO23
pulseview -D -d ols:conn=/dev/ttyUSB0:serialcomm=921600/8n1

# ESP32-S3: native USB, no clock jumper
pulseview -D -d ols:conn=/dev/ttyACM1:serialcomm=3000000/8n1
```
Or from the GUI, connect the device and select **Openbench Logic Sniffer & SUMP compatibles (ols)**.

![PulseView](/docs/images/connect_to_device_pulseview.png)

RLE compresses the serial transfer after capture. Enable it in the Device
configuration dialog. SUMP uses the highest transmitted bit for repeat
counts, so CH15 (or CH7 with only the lower group enabled) is unavailable
in RLE mode. Disable RLE to capture all 16 channels.

![RLE](/docs/images/RLE_enable.png)

For more details, see the [PulseView documentation](https://sigrok.org/wiki/PulseView).

### Troubleshooting

- **Device not detected:** Check the port, baud rate and debug level. The
  SUMP query (`0x02`) expects `1ALS`, not boot messages. On some boards,
  opening the port toggles [DTR/RTS and resets the ESP32](https://docs.espressif.com/projects/esptool/en/latest/esp32/advanced-topics/boot-mode-selection.html).
  Firmware cannot answer during reset. If your board provides an auto-reset
  jumper, disable auto-reset for capture and restore it for flashing.
- **Detected but no samples:** Check the clock jumper on the classic ESP32 only. Try 1,000 samples at
  1 MHz with triggers and RLE disabled. If DMA stops progressing, the
  firmware abandons the capture without sending fabricated samples.
  Stop the acquisition in PulseView, restore the clock and start again.
- **Waiting for a trigger:** While DMA is advancing, the analyzer keeps
  waiting. A SUMP reset (`0x00`) cancels acquisition or transmission
  without rebooting the board. The OLS driver in libsigrok 0.5.2 does not
  send reset on Stop. The LED can stay on until the next capture command
  or trigger. Keep the trigger input stable until you restart acquisition
  so the old capture cannot send data after PulseView has stopped listening.

## Connections

Connect the target and analyzer grounds. The default
[board profiles](ESP32_LogicAnalyzer/board_profiles) use these GPIOs, in channel order:

| Channels | ESP32 | ESP32-S3 DevKitC-1 |
|---|---|---|
| CH0 to CH7 | 21, 19, 18, 5, 4, 15, 13, 12 | 4, 5, 6, 7, 8, 9, 10, 11 |
| CH8 to CH15 | 14, 27, 26, 25, 33, 32, 35, 34 | 12, 13, 14, 15, 16, 17, 18, 21 |

**ESP32-S3:** Leave GPIO38 and GPIO39 unconnected. GPIO38 provides the
sampling clock internally. For a first capture, connect a 1 kHz square
wave to GPIO4 (CH0), disable RLE and triggers, and select 10,000 samples
at 1 MHz. Expect ten cycles.

### Classic ESP32 clock and wiring

| Pin      | Connection                              |
|----------|-----------------------------------------|
| clk_in   | GPIO23 (connect to **clk_out**)         |
| clk_out  | GPIO22 (connect to **clk_in**)          |
| Ground   | Connect the target device's GND to the ESP32 GND         |
| Channels | CH15 - CH0 (connect your signals here)  |

<img src="/docs/images/esp32_la_conn.png" alt="ESP32LA Connection" style="width: 50%;" />

⚠️ **Warning:** GPIO23 is used for I2S input clock and GPIO22 for LEDC output clock.  
Do not use these pins for general I/O. If needed, change them in the code and rewire accordingly.

## Hardware Design (KiCad)

This project includes a custom PCB designed in **KiCad 9** to connect the ESP32 DevKitC V1 with logic analyzer channels and level shifters.

All hardware-related files are located in the [`hardware/`](./hardware) folder and include:

- Complete KiCad project (`.kicad_pro`, `.kicad_sch`, `.kicad_pcb`)
- BOM (`BOM.xlsx`) and CPL (`CPL1.xlsx`) for assembly
- Gerber files (`hardware/gerbers/`) for PCB fabrication
- Optional UART2 debug port
- Level shifter ICs (SN74LVC245A) for 5V input compatibility

> ⚠️ The design is currently under validation. Use at your own risk until physical tests are completed.

### PCB Preview

![3D View of PCB](./hardware/images/pcb_3d.png)

## Attributions

This project is a fork of [ESP32_LogicAnalyzer](https://github.com/EUA/ESP32_LogicAnalyzer), created by [Erdem U. Altinyurt](https://github.com/EUA).

This project uses code from:
- [ok-home/logic_analyzer](https://github.com/ok-home/logic_analyzer) as a reference for the ESP32-S3 LCD_CAM and GDMA port.
- [esp32-cam-demo](https://github.com/igrr/esp32-cam-demo) for I2S DMA.
- [Arduino Logic Analyzer](https://github.com/gillham/logic_analyzer) as a SUMP protocol "template".

## License

This project is licensed under the **GPL 3.0 License**. See the [LICENSE](LICENSE) file for details.
