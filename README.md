# ESP32 LogicAnalyzer

![Status](https://img.shields.io/badge/Status-In%20Development-yellow)
![License](https://img.shields.io/badge/License-GPL%203.0-blue)

A [SUMP](http://dangerousprototypes.com/docs/The_Logic_Sniffer%27s_extended_SUMP_protocol) compatible 16Bit Logic Analyzer for ESP32 MCUs.

<img src="/docs/images/ESP32_LogicAnalyzer_in_PulseView.png" alt="PulseView" style="width: 80%;" />

## Specifications

- Uses **ESP32 I2S DMA** and can capture speeds up to **20 MHz**.
- Supports **8-bit** and **16-bit** operations.
- **128,000 bytes** of DMA storage, **64,000 samples** with or without RLE. I2S stores 16 bits per sample even when only one byte is sent.
- RLE compression supported.
- Default OLS port is **UART0** at **921600 baud, 8N1**.
- You can configure UART ports and high-speed baud rates for OLS communication by editing the definitions in LogicAnalyzerConfig.h.

### Supported Environments

| Environment    | Status | Details                                 |
|----------------|--------|-----------------------------------------|
| PlatformIO     | ✅     | Tested with `platform-espressif32@6.11.0` |
| Arduino IDE    | ✅     | Tested with `Arduino-ESP32 core 3.3.7` |

### Under Development

- WROOVER modules support **2M** samples but only up to **2 MHz** due to bandwidth limits on PSRAM access.
- Analog input support.

## Quick Start Guide

### Environments

#### PlatformIO

1. Install [PlatformIO](https://platformio.org/) in VS Code.
2. Open the project folder in PlatformIO.
3. Build the project and flash it to your ESP32.

From the repository root, use `pio run -e esp32dev` to build or
`pio run -e esp32dev -t upload` to flash. If Python dependencies fail to
install on your host, use an isolated PlatformIO environment (tested with
Core 6.2.0 and Python 3.12.3) or Arduino CLI. PulseView does not need
PlatformIO or a Python helper to communicate with the firmware.

#### Arduino CLI

With Arduino CLI installed, run from the repository root. Replace
`/dev/ttyUSB0` with your board's port.

```bash
arduino-cli core update-index --additional-urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli core install esp32:esp32@3.3.12 --additional-urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli compile --fqbn esp32:esp32:esp32:DebugLevel=none ESP32_LogicAnalyzer
arduino-cli upload -p /dev/ttyUSB0 --fqbn esp32:esp32:esp32:DebugLevel=none ESP32_LogicAnalyzer
```

#### Arduino IDE

1. Install the **ESP32 board support** via the Boards Manager (`esp32 by Espressif Systems`).
2. Open the sketch in `ESP32_LogicAnalyzer/ESP32_LogicAnalyzer.ino`.
3. Select the board you're using (e.g. `ESP32 Dev Module`).
4. Use ESP32 Arduino core version `3.3.7`.
5. Click **Upload**.

**Important:** If you're using UART0 for OLS communication, set **Core Debug Level = None** in the Arduino IDE before compiling, especially for captures above 10 MHz.

### PulseView

Connect **GPIO22 to GPIO23** for the sample clock. Close any serial monitor
and open PulseView with:
```bash
pulseview -D -d ols:conn=/dev/ttyUSB0:serialcomm=921600/8n1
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
- **Detected but no samples:** Check the clock jumper. Try 1,000 samples at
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
- [esp32-cam-demo](https://github.com/igrr/esp32-cam-demo) for I2S DMA.
- [Arduino Logic Analyzer](https://github.com/gillham/logic_analyzer) as a SUMP protocol "template".

## License

This project is licensed under the **GPL 3.0 License**. See the [LICENSE](LICENSE) file for details.
