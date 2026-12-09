// Pi <-> STM32 protocol. Must match pi/heli/protocol.py byte for byte (see docs/protocol.md).
// Frame: COBS( type | payload | crc16_le ) 0x00 ; CRC16-CCITT-FALSE over type+payload; little-endian.
#pragma once
#include <stdint.h>
#include <stddef.h>
#ifndef __cplusplus
#include <assert.h>   /* static_assert in C11 */
#endif

#define MSG_STATE   0x01
#define MSG_COMMAND 0x02

// STATE flags
#define SF_ARMED       (1u << 0)
#define SF_WATCHDOG    (1u << 1)
#define SF_IMU_OK      (1u << 2)
#define SF_ANGLE_LIMIT (1u << 3)
#define SF_ARMING      (1u << 4)
#define SF_KEY_STOP    (1u << 5)   /* '*' pressed on the keypad: motor stopped, latched */
#define SF_GYRO_ONLY   (1u << 6)   /* motor-aware fusion is running on the gyro alone */
// COMMAND flags
#define CF_ARM         (1u << 0)
#define CF_CLEAR_FAULT (1u << 1)

#pragma pack(push, 1)
typedef struct {
  uint8_t  type;        // MSG_STATE
  uint16_t seq;
  uint32_t t_us;
  // Field use in firmware/src/main.c (all calibration and filtering done on the STM32).
  // Angles: 0 = arm hanging straight down, 9000 = horizontal (0.01 deg units).
  uint16_t pot_raw;     // keypad setpoint request in 0.01 deg (key 1 = 9000, key 2 = 7000), 0 = none
  int16_t  gyro[3];     // [0] theta_dot 0.01 deg/s (filtered), [1] fusion trust 0..1000, [2] accel clip count
  int16_t  accel[3];    // [0] theta 0.01 deg (fused), [1] accelerometer-only theta 0.01 deg,
                        // [2] theta_ddot 0.1 deg/s^2
  uint16_t esc_us;      // pulse width being output now
  uint8_t  flags;
  uint16_t cmd_seq_echo;
} StateMsg;             // 26 bytes

typedef struct {
  uint8_t  type;        // MSG_COMMAND
  uint16_t seq;
  uint16_t esc_us;
  uint8_t  flags;
} CommandMsg;           // 6 bytes
#pragma pack(pop)

static_assert(sizeof(StateMsg) == 26, "StateMsg layout");
static_assert(sizeof(CommandMsg) == 6, "CommandMsg layout");

static inline uint16_t crc16_ccitt(const uint8_t *d, size_t n) {
  uint16_t crc = 0xFFFF;
  while (n--) {
    crc ^= (uint16_t)(*d++) << 8;
    for (int i = 0; i < 8; i++) crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : (crc << 1);
  }
  return crc;
}

// Encodes src[0..n) into dst, returns encoded length (no delimiter). dst needs n + n/254 + 1 bytes.
static inline size_t cobs_encode(const uint8_t *src, size_t n, uint8_t *dst) {
  size_t code_idx = 0, out = 1;
  uint8_t code = 1;
  for (size_t i = 0; i < n; i++) {
    if (src[i] == 0) {
      dst[code_idx] = code; code_idx = out++; code = 1;
    } else {
      dst[out++] = src[i];
      if (++code == 0xFF) { dst[code_idx] = code; code_idx = out++; code = 1; }
    }
  }
  dst[code_idx] = code;
  return out;
}

// Decodes in place-safe (src != dst). Returns decoded length, or 0 on error.
static inline size_t cobs_decode(const uint8_t *src, size_t n, uint8_t *dst) {
  size_t i = 0, out = 0;
  while (i < n) {
    uint8_t code = src[i++];
    if (code == 0 || i + code - 1 > n) return 0;
    for (uint8_t j = 1; j < code; j++) dst[out++] = src[i++];
    if (code != 0xFF && i < n) dst[out++] = 0;
  }
  return out;
}
