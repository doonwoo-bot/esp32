# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project map

- `IMU/` is the active ESP-IDF firmware for an ESP32-C3 + GY-521 MPU6050/MPU6500. It is an independent CMake project, not a subdirectory of a root-level IDF build. `hello_c3_demo/` is a separate upstream-style hello-world example, not the IMU firmware.
- `IMU/CMakeLists.txt` adds `../BT_demo/esp_ble` through `EXTRA_COMPONENT_DIRS`; `IMU/main/imu_main.c` owns the sole firmware `app_main()`. Do not add another `app_main()` to the BLE component. The component starts NimBLE in its own FreeRTOS task before sensor setup, so BLE advertising can continue while the IMU initialization retries. `IMU/main/hall_sensor.c` counts GPIO10 falling edges in a GPIO ISR and publishes the count/level from a separate 100 ms FreeRTOS task (also printing a 1-second UART heartbeat), including while the IMU is missing. The main task reads I2C samples, calculates acceleration/gyro/temperature and complementary-filter roll/pitch plus integrated yaw, drives the WS2812 LED, prints serial telemetry, and publishes each successful sample over BLE.
- `BT_demo/esp_ble/` implements the GATT service: a 20-byte maximum read/write/notify echo characteristic, a 20-byte read/notify IMU characteristic, and a 5-byte read/notify Hall characteristic (uint32 little-endian falling-edge count + GPIO10 level). It protects cross-task IMU/Hall frame updates with a mutex. `BT_demo/pc_bt_python/pcbt.py` is the Bleak PC client; the frame's ten little-endian signed 16-bit fields, units, UUIDs and usage are documented in `BT_demo/README.md`. This is BLE GATT, **not** classic Bluetooth SPP or a virtual COM port.
- `IMU/imu_dashboard.py` is a Tkinter dashboard with selectable 115200-baud UART (pyserial) or BLE (Bleak) transport. UART parses formatted lines and the Hall heartbeat, showing raw temperature/interrupt status; BLE subscribes to both the 20-byte IMU characteristic and the 5-byte Hall characteristic, decoding the fields and marking unavailable IMU fields explicitly. The Hall count tile works independently of IMU telemetry. Its LED tile simulates the firmware's GPIO8 threshold/debounce/strobe from received raw accelerometer samples; it does not read back the real LED, and BLE packet loss can shift the displayed phase. The independent `BT_demo/pc_bt_python/pcbt.py` client also uses BLE and does not occupy COM3. `IMU/main/Kconfig.projbuild` configures I2C pins/address and output interval; `IMU/sdkconfig.defaults` enables NimBLE, while `IMU/sdkconfig` holds the current target/flash and generated project configuration.
- `IMU/led_test/` is a separate, older LED experiment, not part of the IMU build. Its GPIO8 active-low `gpio_set_level()` assumption conflicts with the **verified WS2812/RMT hardware** described in root `AGENTS.md`; do not treat it as the current board's LED implementation. `assert/` contains supplied sensor reference material, not a firmware build target.

## Local environment and commands

The verified Windows setup is ESP-IDF v6.1.1 under `C:\esp\v6.1.1\esp-idf`; before building in a fresh PowerShell, apply the full environment-variable/PATH snippet in root `AGENTS.md` (it defines `$idfPy` and `$env:IDF_PATH`; the normal `export.ps1` was unreliable on this machine). From the **repository root**, in that same PowerShell session:

```powershell
& $idfPy "$env:IDF_PATH\tools\idf.py" -C .\IMU build
& $idfPy "$env:IDF_PATH\tools\idf.py" -C .\IMU menuconfig
& $idfPy "$env:IDF_PATH\tools\idf.py" -C .\IMU -p COM3 flash
& $idfPy "$env:IDF_PATH\tools\idf.py" -C .\IMU -p COM3 monitor
```

COM3 is the last observed CP210x port, not a permanent board identity; check it after reconnecting. Flashing changes the physical board, so do not flash just to verify a source edit. Close the serial monitor or dashboard before opening another COM-port client. The current configuration targets `esp32c3` with 2 MB flash; do not increase the flash size or change the partition table without checking the actual board.

Desktop tools, also from the repository root:

```powershell
python -m pip install -r .\IMU\requirements.txt
python .\IMU\imu_dashboard.py
python -m pip install -r .\BT_demo\pc_bt_python\requirements.txt
python .\BT_demo\pc_bt_python\pcbt.py --seconds 10
```

The BLE command and dashboard BLE mode need a BLE-capable PC adapter, a flashed firmware and an available BLE connection; only dashboard serial mode occupies COM3. Run these `python` commands after preparing the ESP-IDF PowerShell PATH in root `AGENTS.md` (the `py` launcher was unavailable on this machine). There is no configured project-wide lint command or firmware/hardware test suite. Dashboard parser and mocked BLE transport tests (no hardware required): `python -I -B -m unittest discover -s .\IMU\tests -p "test_*.py"`; a lightweight syntax check is `python -m py_compile .\IMU\imu_dashboard.py`. Firmware compilation is checked with `idf.py build` above.

`hello_c3_demo/pytest_hello_world.py` is a **separate** pytest-embedded sample, with one-test selection:

```powershell
& $idfPy -m pytest .\hello_c3_demo\pytest_hello_world.py::test_hello_world --target esp32c3 --port COM3
```

That test needs a connected DUT and pytest-embedded fixtures; it is not a test of the IMU firmware. On this machine a `--collect-only` attempt on this selection failed inside the installed `idf-ci` plugin (`TypeError: ... NotSetType`), so do not present the command as a passing test until the plugin configuration is resolved.

## Board constraints

Use root `AGENTS.md` for the complete observed wiring and setup. The exact board model is unknown. Confirmed project pins are GPIO4 = IMU SDA, GPIO9 = IMU SCL (boot strap; retain pull-up), GPIO8 = onboard WS2812 data (also a boot strap; RMT-driven), GPIO10 = 3.3 V digital Hall input (falling-edge counter), and UART0/CP210x for flash and serial logs. Avoid repurposing these pins without checking the schematic and wiring. The MPU6050/MPU6500 variants are selected by `WHO_AM_I`; yaw is gyro integration and drifts without a magnetometer. BLE starts without pairing/encryption, so the existing echo characteristic is only a demonstration channel, not an authenticated command interface.
