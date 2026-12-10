# ESP32-C3 BLE + IMU

The firmware in `IMU/` includes the ESP-IDF component in `BT_demo/esp_ble/` at build time. NimBLE runs in its own FreeRTOS task while the MPU6050/MPU6500 sampling loop, WS2812 LED, and serial output continue. A digital Hall sensor on GPIO10 is counted by an interrupt and reported from a separate FreeRTOS task; BLE and Hall counting start **before** IMU initialization, so both continue working when the IMU is missing.

- Advertised name: `C3-BLE-IMU`
- Service: `12345678-1234-5678-1234-56789abcdef0`
- Echo characteristic: `12345678-1234-5678-1234-56789abcdef1` (read, write, notify; up to 20 bytes)
- IMU characteristic: `12345678-1234-5678-1234-56789abcdef2` (read, notify; 20-byte binary frame)
- Hall characteristic: `12345678-1234-5678-1234-56789abcdef3` (read, notify; 5-byte binary frame)

The Hall frame is `uint32` little-endian falling-edge count since boot followed by a byte for the current GPIO10 level (0 = low, 1 = high). The Hall task reports a count/level change at most every ~100 ms and sends a 1-second heartbeat even when unchanged; the GPIO interrupt still counts short falling edges between reports. A BLE client can also read the latest value immediately after connecting. Pulses are not individually guaranteed as separate BLE notifications.

The IMU frame contains ten signed 16-bit **little-endian** values: `ax, ay, az, gx, gy, gz, temperature_c_x100, roll_deg_x100, pitch_deg_x100, yaw_deg_x100`. The raw accelerometer axes are in counts (divide by 16384 for g); raw gyro axes are in counts (divide by 131 for degrees/s). Yaw is wrapped to ±180 degrees. Before the first successful sensor sample, reading the IMU characteristic returns 20 zero bytes. The standard BLE 23-byte ATT MTU is sufficient for this frame.

For Windows, enable a BLE-capable Bluetooth adapter, disconnect other BLE clients from the board, then run:

```powershell
python -m pip install -r BT_demo\pc_bt_python\requirements.txt
python BT_demo\pc_bt_python\pcbt.py
```

Run the commands above from the repository root. Use `--message "hello"` to write text, or `--seconds 10` to stop after ten seconds. The client subscribes to the IMU, Hall and echo characteristics; no virtual COM port is created. The firmware still uses the CP210x serial port for logging, independently of BLE. The graphical `IMU/imu_dashboard.py` also supports BLE: install `IMU/requirements.txt`, select **蓝牙 BLE**, scan and connect to `C3-BLE-IMU`.

To build and flash, configure the ESP-IDF environment described in root `AGENTS.md`, switch to the `IMU/` directory, and run `idf.py build` and `idf.py -p COM3 flash`. Change COM3 if your board uses another port. `sdkconfig.defaults` enables NimBLE for a fresh project configuration; the existing `IMU/sdkconfig` is also enabled. If the build reports that the 2 MB factory partition is too small, adjust the partition layout or flash configuration for the **actual board flash size**, rather than assuming a larger flash chip.

This demo does not enable pairing or link encryption: do not use it to transmit secrets or accept security-sensitive commands without adding BLE authentication and authorization.
