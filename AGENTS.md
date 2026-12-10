# IMU Project Development Notes

These instructions apply to the ESP32-C3 IMU project in this directory.

## Hardware observed for this project

- SoC identified over serial: ESP32-C3, revision v1.1.
- USB-to-UART bridge identified by Windows: Silicon Labs CP210x. The current port is COM3; it can change after reconnecting the board.
- The onboard RGB LED has been verified to respond to WS2812/RMT data on GPIO8 and show green. Do not control it with `gpio_set_level()` as a conventional LED.
- The IMU project uses an MPU6050/MPU6500-compatible GY-521 module.

The exact development-board model is not recorded. Check the board schematic before assigning any pin beyond the connections verified above.

## ESP-IDF environment

- ESP-IDF: `C:\esp\v6.1.1\esp-idf` (v6.1.1)
- ESP-IDF tools: `C:\Espressif\tools`
- Python: `C:\Espressif\tools\python\v6.1.1\venv\Scripts\python.exe`
- CMake: `C:\Espressif\tools\cmake\4.0.3\bin`
- Ninja: `C:\Espressif\tools\ninja\1.12.1`
- RISC-V toolchain: `C:\Espressif\tools\riscv32-esp-elf\esp-15.2.0_20251204\riscv32-esp-elf\bin`
- ROM ELF files: `C:\Espressif\tools\esp-rom-elfs\20260528`

In a fresh PowerShell session, from this directory, configure the environment as follows. The regular `export.ps1` currently expects environment paths that are not set up consistently on this machine; these explicit settings match the working build environment.

```powershell
$env:IDF_PATH = 'C:\esp\v6.1.1\esp-idf'
$env:ESP_IDF_VERSION = '6.1.1'
$env:IDF_PYTHON_ENV_PATH = 'C:\Espressif\tools\python\v6.1.1\venv'
$env:IDF_PYTHON_CHECK_CONSTRAINTS = '0'
$env:ESP_ROM_ELF_DIR = 'C:\Espressif\tools\esp-rom-elfs\20260528'
$env:PYTHONUTF8 = '1'
$env:Path = 'C:\Espressif\tools\cmake\4.0.3\bin;C:\Espressif\tools\ninja\1.12.1;C:\Espressif\tools\riscv32-esp-elf\esp-15.2.0_20251204\riscv32-esp-elf\bin;C:\Espressif\tools\ccache\4.12.1;C:\Espressif\tools\python\v6.1.1\venv\Scripts;' + $env:Path
$idfPy = 'C:\Espressif\tools\python\v6.1.1\venv\Scripts\python.exe'
```

## Build, flash, and serial monitor

Run from `D:\esp32-c3\IMU` after setting the environment above:

```powershell
& $idfPy "$env:IDF_PATH\tools\idf.py" build
& $idfPy "$env:IDF_PATH\tools\idf.py" -p COM3 flash
& $idfPy "$env:IDF_PATH\tools\idf.py" -p COM3 monitor
```

`flash` also checks/builds the project. Close the serial monitor or dashboard before flashing or opening another monitor because a serial port can only be opened by one program at a time. Use the current COM port if it is no longer COM3.

## ESP32-C3 GPIO reference for this project

ESP32-C3 pins have multiplexed functions. Board routing and attached hardware determine which functions are available. This is a practical reference, not a substitute for the exact board schematic.

| GPIO | Common SoC function / caution | Project use |
| --- | --- | --- |
| 0-4 | ADC1 inputs; GPIO2 is also a boot-strapping pin; GPIO4 is an external JTAG signal when JTAG is enabled | GPIO4 is IMU SDA |
| 5 | ADC2 input; external JTAG signal when enabled | Unassigned |
| 6-7 | External JTAG signals when enabled | Unassigned |
| 8 | Boot-strapping pin; this board's onboard WS2812 RGB LED data input | RMT LED output; reserve it from I2C |
| 9 | Boot-strapping / BOOT function; avoid forcing it low during reset | IMU SCL; keep its I2C pull-up in place |
| 10 | General-purpose GPIO | Hall digital OUT/DO input; falling-edge counter with internal pull-up |
| 11-17 | SPI0/SPI1 signals commonly associated with flash; availability depends on the chip/package/board routing | Avoid unless the board schematic confirms availability |
| 18-19 | Native USB D-/D+ on ESP32-C3 | Do not repurpose when using native USB |
| 20-21 | UART0 RX/TX; used by the current board's USB-to-UART serial console | Keep available for serial programming/logs |

GPIO2, GPIO8, and GPIO9 are strapping pins sampled at reset. Avoid external circuits that force an unintended level during boot. GPIO4-7 can also be assigned to JTAG; this project uses GPIO4 as SDA and does not use external JTAG.

## IMU wiring

Connect the GY-521/MPU6050-compatible module as follows:

| IMU pin | ESP32-C3 project pin |
| --- | --- |
| VCC | 3V3 |
| GND | GND |
| SDA | GPIO4 |
| SCL | GPIO9 |
| AD0 | GND for I2C address `0x68`; 3V3 for `0x69` |

Move SDA from GPIO8 to GPIO4. GPIO8 is reserved for the onboard RGB LED. The I2C SDA/SCL defaults and address are configurable through `idf.py menuconfig` under **MPU6050 IMU**. Internal pull-ups are enabled; external I2C pull-ups are recommended when the breakout board does not already provide them. Power the sensor from 3.3 V unless the breakout's regulator and logic-level compatibility are confirmed.

## Hall digital sensor wiring

For a 3.3 V digital-output Hall module, connect VCC to 3V3, GND to GND and OUT/DO to GPIO10. The firmware enables the internal pull-up, counts falling edges (active-low pulse assumption), and reports the count and current digital level independently of IMU initialization. Confirm that GPIO10 is exposed on the actual board. A 5 V signal must not be connected directly to the ESP32-C3 GPIO; a 5 V-powered module may also pull its output high to 5 V. A module without an onboard pull-up may need an external ~10 kΩ pull-up to 3V3. Analog-only Hall outputs need an ADC-capable pin instead.

## LED behavior

The onboard RGB LED is driven on GPIO8 using the ESP32-C3 RMT peripheral with WS2812 timing. When any one of `ax_g`, `ay_g`, or `az_g` is greater than `1.0` or less than `-1.0` for three consecutive samples, it strobes while cycling red, green, blue, and purple. Three consecutive below-threshold samples stop the effect. The RMT transmit/reset waveform follows the ESP-IDF example at `C:\esp\v6.1.1\esp-idf\examples\peripherals\rmt\led_strip`.

Because the IMU SDA wire was previously connected to GPIO8, it must be physically moved to GPIO4 for IMU reads and RGB LED output to work together.
