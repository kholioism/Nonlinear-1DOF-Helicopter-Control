# Pi ↔ STM32 protocol

UART (USART1, PA9/PA10), 115200 baud, 8N1, 3.3 V logic. Every frame is

```
COBS( type | payload | crc16 ) 0x00
```

- **COBS** removes all zero bytes, so `0x00` always marks the end of a frame. A receiver that starts mid-stream re-synchronises at the next zero.
- **CRC16-CCITT-FALSE** (poly 0x1021, init 0xFFFF, no reflection) is computed over `type + payload` and stored little-endian. Test vector: `"123456789"` → `0x29B1`.
- All fields are little-endian. Structs are packed.

## Who does what

The STM32 (`firmware/src/main.c`) reads the MPU6050, removes the gyro bias, computes the angle with its complementary filter (gyro-only while the motor is above idle), scans the keypad and enforces every safety cut. The Pi receives the finished angle and rate, runs the SMC and sends back one pulse width.

Angles: 0° = arm hanging straight down, 90° = horizontal, increasing as the propeller end rises.

## Timing

The STM32 is the clock. Every 10 ms (100 Hz) it samples the IMU and sends one **STATE** packet (31 bytes on the wire ≈ 2.7 ms at 115200). The Pi answers each STATE packet with one **COMMAND** packet. The STM32 receives by interrupt, so a command arriving during the I²C read is not lost; it is applied at the next tick. The ESC sees it at its next PWM period (20 ms at 50 Hz).

`cmd_seq_echo` lets the Pi measure command-to-echo time; about one tick (≈10 ms) is normal.

## STATE (0x01), STM32 → Pi, 26 bytes

| off | type | field | notes |
|---|---|---|---|
| 0 | u8 | type | 0x01 |
| 1 | u16 | seq | increments every tick |
| 3 | u32 | t_us | DWT time at the sample; the Pi uses its difference as dt |
| 7 | u16 | pot_raw | keypad setpoint request in 0.01° (key 1 → 9000, key 2 → 7000), 0 = none |
| 9 | i16 | gyro[0] | θ̇ in 0.01 °/s (filtered) |
| 11 | i16 | gyro[1] | accelerometer trust in the fusion, 0…1000 (0 = gyro only) |
| 13 | i16 | gyro[2] | accelerometer near-rail count |
| 15 | i16 | accel[0] | θ in 0.01° (fused), 9000 = horizontal |
| 17 | i16 | accel[1] | accelerometer-only θ in 0.01° (diagnostic) |
| 19 | i16 | accel[2] | θ̈ in 0.1 °/s² |
| 21 | u16 | esc_us | pulse width being output now |
| 23 | u8 | flags | bit0 ARMED, bit1 WATCHDOG, bit2 IMU_OK, bit3 ANGLE_LIMIT, bit4 ARMING, bit5 KEY_STOP, bit6 GYRO_ONLY |
| 24 | u16 | cmd_seq_echo | seq of the last valid COMMAND |

## COMMAND (0x02), Pi → STM32, 6 bytes

| off | type | field | notes |
|---|---|---|---|
| 0 | u8 | type | 0x02 |
| 1 | u16 | seq | |
| 3 | u16 | esc_us | used only while armed; clamped to 1000…1250 (`PWM_MAX_US`) |
| 5 | u8 | flags | bit0 ARM (hold high to stay armed), bit1 CLEAR_FAULT |

## Firmware safety rules (enforced on the STM32, regardless of the Pi)

1. **Arming:** ARM must be held for 2 s with a good IMU reading. During that time the ESC gets 1000 µs, then the STM32 reports ARMED.
2. **Disarming:** if ARM drops, the output goes to 1000 µs immediately.
3. **Watchdog:** while armed or arming, if no valid COMMAND arrives for 100 ms, the motor is cut and WATCHDOG is latched.
4. **Angle limit / IMU:** while armed, if the fused angle stays outside `[ANGLE_LIMIT_MIN_DEG, ANGLE_LIMIT_MAX_DEG]` (20°…160°) for 50 ms, or the IMU read fails for 20 ms, the motor is cut and ANGLE_LIMIT is latched.
5. **Keypad stop:** `*` cuts the motor and latches KEY_STOP.
6. **Latched faults** block arming until a COMMAND with CLEAR_FAULT arrives (the GUI's Reset button).
