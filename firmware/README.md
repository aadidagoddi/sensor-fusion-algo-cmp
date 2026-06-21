# Firmware — XIAO nRF52840 Sense IMU BLE streamer

`xiao_imu_ble/xiao_imu_ble.ino` reads the on-board **LSM6DS3TR-C** (6-axis
accelerometer + gyroscope) and streams packed samples over a custom BLE service.
The packet format and UUIDs are defined once in
[`../src/sensorfusion/protocol.py`](../src/sensorfusion/protocol.py) and mirrored
in the sketch — change one, change the other.

## Toolchain (Arduino IDE)

1. **Install the board package.** Arduino IDE → *File ▸ Preferences ▸ Additional
   Boards Manager URLs*, add:
   ```
   https://files.seeedstudio.com/arduino/package_seeeduino_boards_index.json
   ```
   Then *Tools ▸ Board ▸ Boards Manager*, search **"Seeed nRF52"** and install
   **Seeed nRF52 Boards** (the Adafruit Bluefruit-based core — *not* the mbed
   variant; this sketch uses the `bluefruit.h` BLE API).

2. **Select the board.** *Tools ▸ Board ▸ Seeed nRF52 Boards ▸*
   **Seeed XIAO nRF52840 Sense**.

3. **Install the IMU library.** *Tools ▸ Manage Libraries*, search
   **"Seeed Arduino LSM6DS3"** and install it.

4. **Flash.** Connect the board over USB-C, pick the serial port, click Upload.
   If upload fails, double-tap the reset button to enter the UF2 bootloader and
   retry.

## What it does

| Property            | Value                                             |
|---------------------|---------------------------------------------------|
| Advertised name     | `XIAO-IMU`                                         |
| Service UUID        | `9a48ecba-2e92-082f-c079-9e75aae428b0`            |
| Characteristic UUID | `9a48ecba-2e92-082f-c079-9e75aae428b1` (notify)   |
| Packet              | `<I6h` (16 bytes): `millis`, accel int16 ×3, gyro int16 ×3 |
| Accel scale         | `8 g / 32768` per LSB (±8 g)                       |
| Gyro scale          | `2000 dps / 32768` per LSB (±2000 dps)            |
| Stream rate         | 104 Hz (LSM6DS3 ODR step)                          |

Sample values are read as physical units (`g`, `deg/s`) from the library and
re-quantized to int16 using the scales above, so the firmware is independent of
the sensor's configured full-scale range as long as readings stay within ±8 g /
±2000 dps.

## Verifying from the host

Once flashed and advertising, confirm the Python side sees it:

```bash
python -m sensorfusion scan          # list nearby BLE devices, find XIAO-IMU
python -m sensorfusion run --source ble --filters all
```

If you don't have the hardware handy, everything also runs against the built-in
simulator (`--source sim`), which needs no firmware at all.
