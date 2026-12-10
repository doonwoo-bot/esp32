# ESP32-C3 + MPU6050 / MPU6500 (GY-521)

This ESP-IDF project continuously reads and prints the MPU6050's complete standard motion sample:

- Accelerometer X/Y/Z: raw signed counts and converted `g`
- Temperature: raw register value and degrees Celsius (formula selected from chip ID)
- Gyroscope X/Y/Z: raw signed counts and converted degrees/second
- Estimated roll and pitch (complementary filter) and integrated yaw
- `WHO_AM_I` at startup and the interrupt status register on each sample

MPU6050 (`WHO_AM_I=0x68`) and MPU6500 (`WHO_AM_I=0x70`) are supported. Temperature uses `raw / 340 + 36.53` for MPU6050 and `raw / 333.87 + 21` for MPU6500. Both are configured for ±2 g, ±250 degrees/second, and a 100 Hz internal sample rate. Serial output defaults to 10 samples/second and can be changed in `idf.py menuconfig` under **MPU6050 IMU**.

## Wiring

| MPU6050 / GY-521 | ESP32-C3 default |
| --- | --- |
| VCC | 3V3 |
| GND | GND |
| SDA | GPIO4 |
| SCL | GPIO9 |
| AD0 | GND for address `0x68`; 3V3 for `0x69` |

Connect the GY-521 SDA wire to GPIO4 (move it from GPIO8 if previously connected there). GPIO8 is reserved for the onboard WS2812 RGB LED. Change SDA, SCL, or I2C address in `idf.py menuconfig` if your board uses different pins. The internal pull-ups are enabled; external pull-ups on SDA/SCL are recommended for reliable I2C communication. Power the GY-521 from 3.3 V unless the breakout board's regulator and logic-level compatibility are known.

Connect a **3.3 V digital-output Hall module** VCC→3V3, GND→GND, OUT/DO→GPIO10. The firmware enables an internal pull-up and counts each **falling edge** (assumes active-low output). The count resets on reboot; `HALL COUNT=<n> LEVEL=<0|1>` is printed at changes and at least once per second, even when the IMU cannot initialize. Hall BLE updates are sent from an independent task about every 100 ms on change (plus a 1-second heartbeat). No debounce is applied: noisy sensor edges can count more than once. Confirm the module's output never drives GPIO10 above 3.3 V; a 5 V output must not be connected directly. For a bare/open-collector sensor with no onboard pull-up, add an external ~10 kΩ pull-up to 3V3 for reliable signals. If your Hall output is active-high, change the GPIO interrupt edge in `main/hall_sensor.c` and the displayed level labels.

The onboard RGB LED on GPIO8 is controlled using the ESP32-C3 RMT peripheral with WS2812 timing. When any acceleration axis exceeds 1 g or falls below -1 g for three consecutive samples, the LED rapidly strobes while cycling red, green, blue, and purple. It turns off after the acceleration stays below the threshold for three consecutive samples.

## Build and flash

From this directory, with ESP-IDF exported in the shell:

```powershell
idf.py set-target esp32c3
idf.py menuconfig
idf.py build
idf.py -p COMx flash monitor
```

The reported yaw is gyro integration and will drift over time. The MPU6050 has no magnetometer, so absolute yaw cannot be obtained from this sensor alone. Roll/pitch and gyro values are uncalibrated; bias calibration is needed for improved accuracy.

## BLE communication with a PC

The firmware also runs a BLE peripheral named `C3-BLE-IMU` in the background. The ESP-IDF BLE component lives in `../BT_demo/esp_ble/` and the PC Python client lives in `../BT_demo/pc_bt_python/`. It provides a read/write/notify echo characteristic plus separate read/notify IMU and Hall characteristics; the existing UART output, LED, and sensor sampling continue running. For the GATT UUIDs, 20-byte IMU frame format, Python setup, and usage, see `../BT_demo/README.md`. This is BLE GATT, not a Bluetooth virtual COM port.

## Live Python dashboard

The desktop dashboard supports **serial or BLE**. Both modes show acceleration, angular velocity, temperature, estimated orientation, a yaw compass pointer, a projected 3D acceleration vector, and a simulated GPIO8 RGB LED. The LED simulation uses the same rule as the firmware: any raw acceleration axis strictly above +1.0 g or below -1.0 g for three consecutive received samples starts alternating red/off/green/off/blue/off/purple/off; three consecutive in-range samples stop it. This is an estimate from received samples, **not** telemetry of the physical LED state, so dropped BLE notifications can desynchronize its phase. Serial also shows raw temperature and the interrupt status; the BLE frame does not contain those two fields, so the dashboard labels them unavailable rather than inventing values.

From `IMU/`, using a Python interpreter with Tkinter support:

```powershell
python -m pip install -r requirements.txt
python .\imu_dashboard.py
```

Choose **串口** and the ESP32-C3 COM port for 115200-baud UART. Close any other serial monitor first, since only one program can open the COM port at a time. Or choose **蓝牙 BLE**, click **刷新**, select a `C3-BLE-IMU` device and connect; the computer needs a BLE-capable adapter and no other BLE client should hold the connection. The Bluetooth path subscribes to IMU (20-byte frame) and Hall (5-byte count/level frame) notifications; the Hall counter is also updated from UART heartbeat lines. The Hall tile remains functional even when IMU data is unavailable.  BLE does not create a virtual COM port. If the sensor is not responding, BLE may connect but no IMU samples will be sent.

The LED tile sits directly below the acceleration readings; use the dashboard's vertical scrollbar to reach the other panels in a short window. The parser, mocked BLE transport, and LED state machine can be tested without a board from the repository root using `python -I -B -m unittest discover -s IMU/tests -p "test_*.py"`.
