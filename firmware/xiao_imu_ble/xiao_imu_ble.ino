/*
 * xiao_imu_ble — IMU streamer for the Seeed XIAO nRF52840 Sense.
 *
 * Reads the on-board LSM6DS3TR-C (6-axis accel + gyro) and streams packed
 * samples over a custom BLE GATT service as notifications. The packet layout and
 * UUIDs match src/sensorfusion/protocol.py exactly:
 *
 *   little-endian  <I6h  (16 bytes):
 *     uint32 millis        device millis() timestamp
 *     int16  ax, ay, az    accel raw, scale ACCEL_SCALE_G  -> g
 *     int16  gx, gy, gz    gyro  raw, scale GYRO_SCALE_DPS -> deg/s
 *
 * Board package: "Seeed nRF52 Boards" (Adafruit Bluefruit core).
 * Libraries:     Adafruit Bluefruit nRF52 (bundled), "Seeed Arduino LSM6DS3".
 *
 * See firmware/README.md for the full toolchain setup.
 */

#include <Arduino.h>
#include <bluefruit.h>
#include "LSM6DS3.h"
#include "Wire.h"

// ---- Must match src/sensorfusion/protocol.py -----------------------------
static const float ACCEL_SCALE_G   = 8.0f    / 32768.0f;  // +/- 8 g
static const float GYRO_SCALE_DPS  = 2000.0f / 32768.0f;  // +/- 2000 dps
static const uint16_t STREAM_HZ    = 104;                 // LSM6DS3 ODR step

// 128-bit UUIDs as little-endian byte arrays (reverse of the string form).
// Service  9a48ecba-2e92-082f-c079-9e75aae428b0
// Char     9a48ecba-2e92-082f-c079-9e75aae428b1
static const uint8_t UUID_SERVICE[16] = {
  0xb0, 0x28, 0xe4, 0xaa, 0x75, 0x9e, 0x79, 0xc0,
  0x2f, 0x08, 0x92, 0x2e, 0xba, 0xec, 0x48, 0x9a
};
static const uint8_t UUID_CHAR[16] = {
  0xb1, 0x28, 0xe4, 0xaa, 0x75, 0x9e, 0x79, 0xc0,
  0x2f, 0x08, 0x92, 0x2e, 0xba, 0xec, 0x48, 0x9a
};

// I2C address 0x6A on the XIAO Sense (SDO/SA0 tied low).
LSM6DS3 imu(I2C_MODE, 0x6A);

BLEService        imuService(UUID_SERVICE);
BLECharacteristic imuChar(UUID_CHAR);

static const uint32_t STREAM_INTERVAL_US = 1000000UL / STREAM_HZ;
static uint32_t lastSampleMicros = 0;

#pragma pack(push, 1)
struct ImuPacket {
  uint32_t millis;
  int16_t  ax, ay, az;
  int16_t  gx, gy, gz;
};
#pragma pack(pop)

static int16_t clamp16(float v) {
  if (v >  32767.0f) return  32767;
  if (v < -32768.0f) return -32768;
  return (int16_t)lroundf(v);
}

void startAdvertising() {
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addService(imuService);
  // The 128-bit service UUID nearly fills the 31-byte advertising packet, so put
  // the (longer) device name in the scan response to avoid it being truncated to
  // "XIAO-". Active scanners (incl. bleak) read both.
  Bluefruit.ScanResponse.addName();
  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(32, 244);   // in 0.625 ms units
  Bluefruit.Advertising.setFastTimeout(30);
  Bluefruit.Advertising.start(0);                // 0 = advertise forever
}

void setup() {
  Serial.begin(115200);

  if (imu.begin() != 0) {
    // IMU failed to init: blink the LED so the failure is visible.
    pinMode(LED_BUILTIN, OUTPUT);
    while (true) { digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN)); delay(150); }
  }

  Bluefruit.begin();
  Bluefruit.setTxPower(4);
  Bluefruit.setName("XIAO-IMU");

  imuService.begin();

  imuChar.setProperties(CHR_PROPS_NOTIFY);
  imuChar.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
  imuChar.setFixedLen(sizeof(ImuPacket));
  imuChar.begin();

  startAdvertising();
}

void loop() {
  // Pace the stream to STREAM_HZ regardless of loop overhead.
  uint32_t now = micros();
  if ((uint32_t)(now - lastSampleMicros) < STREAM_INTERVAL_US) return;
  lastSampleMicros = now;

  if (!Bluefruit.connected()) return;

  ImuPacket pkt;
  pkt.millis = millis();
  pkt.ax = clamp16(imu.readFloatAccelX() / ACCEL_SCALE_G);
  pkt.ay = clamp16(imu.readFloatAccelY() / ACCEL_SCALE_G);
  pkt.az = clamp16(imu.readFloatAccelZ() / ACCEL_SCALE_G);
  pkt.gx = clamp16(imu.readFloatGyroX()  / GYRO_SCALE_DPS);
  pkt.gy = clamp16(imu.readFloatGyroY()  / GYRO_SCALE_DPS);
  pkt.gz = clamp16(imu.readFloatGyroZ()  / GYRO_SCALE_DPS);

  imuChar.notify(&pkt, sizeof(pkt));
}
