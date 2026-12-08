# Pi ↔ STM32 protocol

UART, 460800 baud, 8N1, 3.3 V logic. Every frame is

```
COBS( type | payload | crc16 ) 0x00
```

- **COBS** removes all zero bytes, so `0x00` always marks the end of a frame. A receiver that starts mid-stream re-synchronises at the next zero.
- **CRC16-CCITT-FALSE** (poly 0x1021, init 0xFFFF, no reflection) is computed over `type + payload` and stored little-endian. Test vector: `"123456789"` → `0x29B1`.
- All fields are little-endian. Structs are packed.

## Timing

The STM32 is the clock. Every 5 ms it samples the sensors and sends one **STATE** packet. The Pi answers each STATE packet with one **COMMAND** packet. On the STM32 the received pulse width goes straight to the ESC timer; the ESC sees it at its next PWM period (2.5 ms at 400 Hz).

`cmd_seq_echo` lets the Pi measure command-to-echo time. That figure includes waiting for the next tick, so about one tick (≈5 ms) is normal.

## STATE (0x01), STM32 → Pi, 26 bytes

| off | type | field | notes |
|---|---|---|---|
| 0 | u8 | type | 0x01 |
| 1 | u16 | seq | increments every tick |
| 3 | u32 | t_us | `micros()` at the sample; the Pi uses its difference as dt |
| 7 | u16 | pot_raw | sum of 16 × 12-bit ADC readings, 0…65520 (meaningless if no pot is fitted) |
| 9 | i16[3] | gyro | MPU6050 raw, ±500 dps → 65.5 LSB/(°/s) |
| 15 | i16[3] | accel | MPU6050 raw, ±4 g → 8192 LSB/g |
| 21 | u16 | esc_us | pulse width being output now |
| 23 | u8 | flags | bit0 ARMED, bit1 WATCHDOG, bit2 IMU_OK, bit3 ANGLE_LIMIT, bit4 ARMING |
| 24 | u16 | cmd_seq_echo | seq of the last valid COMMAND |

## COMMAND (0x02), Pi → STM32, 6 bytes

| off | type | field | notes |
|---|---|---|---|
| 0 | u8 | type | 0x02 |
| 1 | u16 | seq | |
| 3 | u16 | esc_us | used only while armed; clamped to 1000…2000 |
| 5 | u8 | flags | bit0 ARM (hold high to stay armed), bit1 CLEAR_FAULT |

## Firmware safety rules (enforced on the STM32, regardless of the Pi)

1. **Arming:** ARM must be held for 2 s. During that time the ESC gets 1000 µs, then the STM32 reports ARMED.
2. **Disarming:** if ARM drops, the output goes to 1000 µs immediately.
3. **Watchdog:** while armed or arming, if no valid COMMAND arrives for 100 ms, the motor is cut and the WATCHDOG fault is latched.
4. **Hard angle limit:** while armed, if the accelerometer tilt `atan2(a_radial, a_normal)` stays outside `[ACC_LIMIT_MIN_DEG, ACC_LIMIT_MAX_DEG]` for 50 ms, or the IMU stops answering for 20 ms, the motor is cut and the ANGLE_LIMIT fault is latched. With `USE_POT_LIMIT = true` the check uses `pot_raw` against `[POT_LIMIT_MIN, POT_LIMIT_MAX]` instead.
5. **Latched faults:** they block arming until a COMMAND with CLEAR_FAULT arrives.
