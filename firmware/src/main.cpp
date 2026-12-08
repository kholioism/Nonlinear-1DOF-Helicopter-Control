// 1-DOF helicopter low-level firmware - STM32F103C8 "Blue Pill", STM32duino core.
//
// Role: hard real-time I/O + safety. The controller runs on the Raspberry Pi.
//   every 5 ms (200 Hz): sample pot (16x oversampled) + MPU6050 -> send STATE packet
//   on every COMMAND: update ESC pulse (only while armed)
//   safety: ESC arming sequence, command watchdog, hard angle limit - all latched
//   angle for the hard limit: MPU6050 accelerometer by default (no pot needed), or the pot
//
// Wiring
//   PA0  <- potentiometer wiper (OPTIONAL; pot ends to 3.3 V and GND)
//   PA8  -> ESC signal (TIM1_CH1); ESC GND to Blue Pill GND. Do NOT feed the ESC's BEC 5 V
//           into the Blue Pill if it is also powered over USB.
//   PA9  -> Pi GPIO15 (RXD, pin 10)      PA10 <- Pi GPIO14 (TXD, pin 8)      GND <-> Pi GND (pin 6)
//   PB6  -> MPU6050 SCL                  PB7  <-> MPU6050 SDA               MPU VCC 3.3 V
//   PC13    on-board LED: slow blink = disarmed, fast = arming, solid = armed, very fast = fault
#include <Arduino.h>
#include <Wire.h>

#include "mpu6050.h"
#include "protocol.h"

// ------------------------------------------------------------------ settings
static const uint32_t BAUD = 460800;
static const uint32_t TICK_US = 5000;          // 200 Hz state packets
static const uint32_t ESC_PWM_HZ = 400;        // most BLHeli/SimonK ESCs accept 400 Hz. Old ESC? -> 50
static const uint16_t ESC_OFF_US = 1000;       // motor off / arming pulse
static const uint16_t ESC_MAX_US = 2000;
static const uint32_t ARM_MS = 2000;           // hold ESC_OFF this long before accepting throttle
static const uint32_t WATCHDOG_MS = 100;       // no valid command for this long -> cut + latch
// Hard angle limit source. false: accelerometer angle (gyro + accel rig, default). true: pot.
static const bool USE_POT_LIMIT = false;
static const uint16_t POT_LIMIT_MIN = 0;       // hard angle limits in raw pot counts.
static const uint16_t POT_LIMIT_MAX = 65535;   //   Set after calibration (disabled at 0..65535).
// Accelerometer limit: static tilt from gravity, theta = atan2(sr*a[radial], sn*a[normal]).
// Same axes/signs as sensors.accel in the Pi config. Wide on purpose: prop vibration and
// centripetal terms are not corrected here, the Pi applies the tight limits.
static const int ACC_RADIAL_AXIS = 0, ACC_RADIAL_SIGN = 1;   // along the arm, towards the motor
static const int ACC_NORMAL_AXIS = 2, ACC_NORMAL_SIGN = 1;   // normal to the arm, up at theta = 0
static const float ACC_LIMIT_MIN_DEG = -75.0f;  // set just inside the mechanical stops
static const float ACC_LIMIT_MAX_DEG = 65.0f;
static const uint8_t ACC_LIMIT_TICKS = 10;      // must stay outside 50 ms before it trips
static const uint8_t IMU_LOST_TICKS = 4;        // armed with no IMU for 20 ms -> cut (accel mode)
static const int POT_PIN = PA0;
static const int ESC_PIN = PA8;
static const int LED_PIN = PC13;

// ------------------------------------------------------------------ your IMU code (optional)
// If you calibrate/filter the MPU6050 yourself, put it in userImu(). It runs every tick (dt = 5 ms)
// right after the burst read, before the safety checks and before the STATE packet is sent.
//   IMU_OUTPUT_ANGLE = false: correct accel[] / gyro[] in place and keep raw LSB units
//       (8192 LSB/g, 65.5 LSB/(deg/s)). Pi config: sensors.imu_processing: external_axes
//   IMU_OUTPUT_ANGLE = true : write theta (0 = horizontal, + = propeller end up) to accel[0]
//       in 0.01 deg and theta_dot to gyro[0] in 0.01 deg/s. Pi: imu_processing: external_angle
// Leave the body empty to send raw values (Pi config imu_processing: pi or python).
static const bool IMU_OUTPUT_ANGLE = false;
static void userImu(int16_t accel[3], int16_t gyro[3], float dt) {
  (void)accel; (void)gyro; (void)dt;
}

// ------------------------------------------------------------------ globals
#define PiSerial Serial1  // USART1: PA10 = RX, PA9 = TX on the Blue Pill (core 2.x and 3.x)
MPU6050 imu;
HardwareTimer *escTimer = nullptr;
uint32_t escChannel = 0;

static uint16_t escUs = ESC_OFF_US;
static bool armed = false, arming = false, faultWatchdog = false, faultAngle = false;
static uint32_t armingStartMs = 0, lastCmdMs = 0;
static uint16_t lastCmdSeq = 0, stateSeq = 0;
static uint16_t lastPot = 0;
static uint8_t accOutTicks = 0, imuLostTicks = 0;
static uint8_t rxBuf[32];
static size_t rxLen = 0;
static uint32_t nextTickUs = 0;

static void setEsc(uint16_t us) {
  if (us < ESC_OFF_US) us = ESC_OFF_US;
  if (us > ESC_MAX_US) us = ESC_MAX_US;
  escUs = us;
  escTimer->setCaptureCompare(escChannel, us, MICROSEC_COMPARE_FORMAT);
}

static void disarm() {
  armed = arming = false;
  setEsc(ESC_OFF_US);
}

static void handleCommand(const CommandMsg &c) {
  lastCmdMs = millis();
  lastCmdSeq = c.seq;
  if (c.flags & CF_CLEAR_FAULT) faultWatchdog = faultAngle = false;
  if (!(c.flags & CF_ARM) || faultWatchdog || faultAngle) { disarm(); return; }
  if (!armed) {
    if (!arming) { arming = true; armingStartMs = millis(); }
    setEsc(ESC_OFF_US);
    if (millis() - armingStartMs >= ARM_MS) { armed = true; arming = false; }
    return;
  }
  setEsc(c.esc_us);
}

static void pollSerial() {
  while (PiSerial.available()) {
    uint8_t b = PiSerial.read();
    if (b != 0) {
      if (rxLen < sizeof(rxBuf)) rxBuf[rxLen++] = b; else rxLen = sizeof(rxBuf) + 1;  // overflow mark
      continue;
    }
    if (rxLen > 0 && rxLen <= sizeof(rxBuf)) {
      uint8_t raw[sizeof(rxBuf)];
      size_t n = cobs_decode(rxBuf, rxLen, raw);
      if (n == sizeof(CommandMsg) + 2) {
        uint16_t crc = raw[n - 2] | (raw[n - 1] << 8);
        if (crc == crc16_ccitt(raw, n - 2) && raw[0] == MSG_COMMAND) {
          CommandMsg c;
          memcpy(&c, raw, sizeof(c));
          handleCommand(c);
        }
      }
    }
    rxLen = 0;
  }
}

static uint16_t readPot() {
  uint32_t sum = 0;
  for (int i = 0; i < 16; i++) sum += analogRead(POT_PIN);  // 12-bit each
  return (uint16_t)sum;                                      // 0..65520
}

static void sendState(const int16_t accel[3], const int16_t gyro[3]) {
  StateMsg m;
  m.type = MSG_STATE;
  m.seq = ++stateSeq;
  m.t_us = micros();
  m.pot_raw = lastPot;
  for (int i = 0; i < 3; i++) { m.gyro[i] = gyro[i]; m.accel[i] = accel[i]; }
  m.esc_us = escUs;
  m.flags = (armed ? SF_ARMED : 0) | (arming ? SF_ARMING : 0) | (faultWatchdog ? SF_WATCHDOG : 0) |
            (faultAngle ? SF_ANGLE_LIMIT : 0) | (imu.ok() ? SF_IMU_OK : 0);
  m.cmd_seq_echo = lastCmdSeq;

  uint8_t raw[sizeof(StateMsg) + 2];
  memcpy(raw, &m, sizeof(m));
  uint16_t crc = crc16_ccitt(raw, sizeof(m));
  raw[sizeof(m)] = crc & 0xFF;
  raw[sizeof(m) + 1] = crc >> 8;
  uint8_t enc[sizeof(raw) + 3];
  size_t n = cobs_encode(raw, sizeof(raw), enc);
  enc[n++] = 0;
  PiSerial.write(enc, n);
}

static void led(uint32_t nowMs) {
  uint32_t period = (faultWatchdog || faultAngle) ? 100 : arming ? 250 : armed ? 0 : 1000;
  bool on = period == 0 ? true : ((nowMs / (period / 2)) & 1);
  digitalWrite(LED_PIN, on ? LOW : HIGH);  // PC13 LED is active low
}

void setup() {
  pinMode(LED_PIN, OUTPUT);
  analogReadResolution(12);

  // ESC PWM on PA8 / TIM1_CH1, pulse width set in microseconds
  PinName pin = digitalPinToPinName(ESC_PIN);
  TIM_TypeDef *inst = (TIM_TypeDef *)pinmap_peripheral(pin, PinMap_PWM);
  escChannel = STM_PIN_CHANNEL(pinmap_function(pin, PinMap_PWM));
  escTimer = new HardwareTimer(inst);
  escTimer->setMode(escChannel, TIMER_OUTPUT_COMPARE_PWM1, pin);
  escTimer->setOverflow(ESC_PWM_HZ, HERTZ_FORMAT);
  escTimer->setCaptureCompare(escChannel, ESC_OFF_US, MICROSEC_COMPARE_FORMAT);
  escTimer->resume();

  PiSerial.begin(BAUD);
  Wire.setSDA(PB7);
  Wire.setSCL(PB6);
  Wire.begin();
  imu.begin();
  nextTickUs = micros() + TICK_US;
}

void loop() {
  pollSerial();

  uint32_t now = micros();
  if ((int32_t)(now - nextTickUs) < 0) return;
  nextTickUs += TICK_US;
  if ((int32_t)(now - nextTickUs) > (int32_t)TICK_US) nextTickUs = now + TICK_US;  // overran, resync

  uint32_t nowMs = millis();
  // --- safety
  if ((armed || arming) && nowMs - lastCmdMs > WATCHDOG_MS) { faultWatchdog = true; disarm(); }
  lastPot = readPot();
  if (USE_POT_LIMIT && armed && (lastPot < POT_LIMIT_MIN || lastPot > POT_LIMIT_MAX)) {
    faultAngle = true;
    disarm();
  }

  // --- sensors -> Pi
  static int16_t accel[3] = {0, 0, 0}, gyro[3] = {0, 0, 0};
  bool imuFresh = imu.read(accel, gyro);
  if (imuFresh) userImu(accel, gyro, TICK_US * 1e-6f);
  if (!imuFresh) {
    static uint32_t retryMs = 0;
    if (nowMs - retryMs > 500) { retryMs = nowMs; imu.begin(); }  // hot-plug / glitch recovery
  }
  if (!USE_POT_LIMIT) {
    // without a pot the IMU is the only angle sensor: losing it while armed is an angle fault
    imuLostTicks = imuFresh ? 0 : (imuLostTicks < 255 ? imuLostTicks + 1 : 255);
    if ((armed || arming) && imuLostTicks > IMU_LOST_TICKS) { faultAngle = true; disarm(); }
    if (imuFresh) {
      float th = IMU_OUTPUT_ANGLE
                     ? accel[0] * 0.01f
                     : atan2f((float)(ACC_RADIAL_SIGN * accel[ACC_RADIAL_AXIS]),
                              (float)(ACC_NORMAL_SIGN * accel[ACC_NORMAL_AXIS])) * (180.0f / PI);
      bool out = th < ACC_LIMIT_MIN_DEG || th > ACC_LIMIT_MAX_DEG;
      accOutTicks = out ? (accOutTicks < 255 ? accOutTicks + 1 : 255) : 0;
      if (armed && accOutTicks > ACC_LIMIT_TICKS) { faultAngle = true; disarm(); }
    }
  }
  sendState(accel, gyro);
  led(nowMs);
}
