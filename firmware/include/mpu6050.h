// Minimal MPU6050 driver: +-500 dps gyro, +-4 g accel, DLPF 44 Hz, 1 kHz internal rate.
#pragma once
#include <Arduino.h>
#include <Wire.h>

class MPU6050 {
 public:
  explicit MPU6050(uint8_t addr = 0x68) : addr_(addr) {}

  bool begin() {
    Wire.setClock(400000);
    if (!write(0x6B, 0x80)) return false;  // PWR_MGMT_1: device reset
    delay(100);
    write(0x6B, 0x01);                     // clock = PLL with gyro X
    write(0x19, 0x00);                     // SMPLRT_DIV: 1 kHz / (1 + 0)
    write(0x1A, 0x03);                     // CONFIG: DLPF_CFG = 3 -> ~44 Hz gyro / accel bandwidth
    write(0x1B, 0x08);                     // GYRO_CONFIG: +-500 dps
    write(0x1C, 0x08);                     // ACCEL_CONFIG: +-4 g
    uint8_t who = read8(0x75);
    // genuine parts answer 0x68; common clones answer 0x70, 0x72 or 0x98 and work the same
    ok_ = (who == 0x68 || who == 0x70 || who == 0x72 || who == 0x98);
    return ok_;
  }

  // Reads accel + gyro in one burst (14 bytes, ~0.4 ms at 400 kHz). Returns false on bus error.
  bool read(int16_t accel[3], int16_t gyro[3]) {
    Wire.beginTransmission(addr_);
    Wire.write(0x3B);
    if (Wire.endTransmission(false) != 0) { ok_ = false; return false; }
    if (Wire.requestFrom((int)addr_, 14) != 14) { ok_ = false; return false; }
    uint8_t b[14];
    for (int i = 0; i < 14; i++) b[i] = Wire.read();
    for (int i = 0; i < 3; i++) {
      accel[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);
      gyro[i] = (int16_t)((b[8 + 2 * i] << 8) | b[9 + 2 * i]);  // skip temperature at 6..7
    }
    ok_ = true;
    return true;
  }

  bool ok() const { return ok_; }

 private:
  bool write(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(addr_);
    Wire.write(reg);
    Wire.write(val);
    return Wire.endTransmission() == 0;
  }
  uint8_t read8(uint8_t reg) {
    Wire.beginTransmission(addr_);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return 0;
    if (Wire.requestFrom((int)addr_, 1) != 1) return 0;
    return Wire.read();
  }
  uint8_t addr_;
  bool ok_ = false;
};
