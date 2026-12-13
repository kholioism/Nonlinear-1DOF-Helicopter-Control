# Wiring

Pin assignments come from `firmware/src/main.c` (Khalid's bench firmware plus the Pi link).
The STM32 does all sensing, filtering and safety; the Pi only computes the SMC.

```
 Raspberry Pi 4B                 STM32 Blue Pill                    Peripherals
 ───────────────                 ───────────────                    ───────────
 pin 2  5V          ───────────► 5V
 pin 6  GND         ──────────── GND
 pin 8  GPIO14 TXD  ───────────► PA10 RX   (USART1, 115200 8N1)
 pin 10 GPIO15 RXD  ◄─────────── PA9  TX
                                 3V3 ─────────────────────────────► MPU6050 VCC
                                 GND ─────────────────────────────  MPU6050 GND, AD0
                                 PB12 SCL ────────────────────────► MPU6050 SCL   (software I2C)
                                 PB13 SDA ◄──────────────────────►  MPU6050 SDA
                                 PA0 TIM2_CH1 ────────────────────► ESC signal (50 Hz, 1000–1250 µs)
                                 GND ─────────────────────────────  ESC signal GND
                                 PB15 PA8 PA7 PA6 ────────────────► keypad rows R1..R4
                                 PA5  PA4 PA3 PA2 ◄──────────────── keypad columns C1..C4
                                 PB5 RS, PB6 RW, PB7 EN ──────────► 16x2 LCD (optional, LCD_ENABLE)
                                 PB8..PB11 ───────────────────────► LCD D4..D7
                                 PB2 ─────────────────────────────► "armed" indicator LED
                                 PC13 = on-board status LED
                                 SWD  = ST-Link (flashing)

 PSU ──► E-stop switch ──► ESC power in ;  ESC motor out (3 wires) ──► motor
 Pi power: USB-C 5V 3A supply
```

## Connection list

| From | To | Purpose |
|---|---|---|
| Pi pin 2 (5V) | Blue Pill 5V | powers the Blue Pill |
| Pi pin 6 (GND) | Blue Pill GND | common ground |
| Pi pin 8 (GPIO14 TXD) | Blue Pill PA10 (RX) | UART Pi → STM32, 115200 baud |
| Pi pin 10 (GPIO15 RXD) | Blue Pill PA9 (TX) | UART STM32 → Pi |
| Blue Pill 3V3 / GND | MPU6050 VCC / GND (AD0 to GND → address 0x68) | IMU power |
| Blue Pill PB12 / PB13 | MPU6050 SCL / SDA | software I²C (open drain) |
| Blue Pill PA0 | ESC signal | TIM2 PWM, 50 Hz, 1000 µs idle, 1250 µs ceiling |
| Blue Pill PB15, PA8, PA7, PA6 | keypad R1, R2, R3, R4 | rows (open drain) |
| Blue Pill PA5, PA4, PA3, PA2 | keypad C1, C2, C3, C4 | columns (pull-up) |
| Blue Pill PB5..PB11 | LCD RS, RW, EN, D4..D7 | optional, `LCD_ENABLE 1` |
| Blue Pill PB2 | LED + resistor to GND | on while armed |
| PSU → E-stop → ESC power | ESC → motor (3 phase wires) | motor power |

## Keypad

| Key | Action |
|---|---|
| 1 | request 90° (horizontal). The Pi takes it as the setpoint. |
| 2 | request 70°. |
| * | stop: motor to idle at once, latched on the STM32 until you press **Reset** in the Pi GUI. |

## Before power-up

- TX goes to RX (pin 8 → PA10, pin 10 → PA9).
- Share every ground: Pi, Blue Pill and ESC signal ground.
- One power source for the Blue Pill (Pi pin 2 here): no USB at the same time, and leave the ESC's red BEC wire unconnected.
- When flashing with the board powered from the Pi, connect only SWDIO, SWCLK and GND of the ST-Link.
- Keep the arm still for the first ~6 s after reset: the STM32 averages 500 gyro samples for the bias.
- Check `ANGLE_OFFSET` (raw fused angle with the arm horizontal) and `IMU_DIRECTION` in `main.c` for your mounting.
- Set `ANGLE_LIMIT_MIN_DEG` / `ANGLE_LIMIT_MAX_DEG` in `main.c` just inside your mechanical stops.
- Fit a physical E-stop switch in the motor supply, within reach. Remove the propeller for the first tests.
- Route ESC/motor wires away from the I²C and UART wires.

## Link troubleshooting

`python -m heli monitor` prints `no packet in 0.5 s: …` when no complete, CRC-valid STATE frame arrived. The text after it says which case you are in:

- **nothing received**: no byte at all reached the Pi. Work down the list below.
- **N bytes but M bad frames**: bytes arrive but don't decode. Baud mismatch (`UART_BAUD` in `main.c` vs `link.baud`), a different firmware, or noise. Run `python -m heli monitor --raw`: a healthy STM32 sends 31-byte frames, each ending in `00`, with `01` as the second byte.

Check in this order:

1. **STM32 running this firmware.** After reset the PC13 LED stays dark for about 6 s (IMU init and gyro calibration, nothing is sent), then blinks once a second. A slow blink means the main loop is running and sending 100 packets/s. No blink: the firmware from this repo isn't flashed (your older bench firmware has no Pi link), the BOOT0 jumper isn't at 0, or it stopped at start-up.
2. **Pi UART alone.** Unplug the two UART wires from the STM32, put a jumper between Pi pin 8 and pin 10, and run `python -m heli loopback`. PASS means the Pi side is fine.
3. **Pi serial setup** (`monitor` and `loopback` print warnings for these):
   - `ls -l /dev/serial0` should point to `ttyAMA0` (after `dtoverlay=disable-bt`). `ttyS0` is the mini UART; it works but its baud follows the CPU clock.
   - `cat /proc/cmdline` must not contain `console=serial0`, `console=ttyS0` or `console=ttyAMA0`. If it does, the Linux login console is reading the STM32's bytes: raspi-config → Interface → Serial Port → login shell **No**, hardware **Yes**, reboot.
   - Your user must be in the `dialout` group (or run with `sudo`).
4. **Wires.** STM32 PA9 → Pi **physical pin 10** (GPIO15 RXD), Pi **physical pin 8** (GPIO14 TXD) → PA10, and a GND wire between the boards. Pin 8/10 are physical pin numbers, not GPIO numbers. Swapping TX and RX by mistake is harmless at 3.3 V, so if in doubt swap them and try again. Both boards are 3.3 V logic, so wire them directly; never put a 5 V USB-serial adapter on the Pi's RX.
5. **Baud.** `UART_BAUD 115200U` in `main.c` and `link.baud: 115200` in `config/default.yaml` (and in your `config/local.yaml` if it sets one).

### Arm does nothing

Arming needs both directions of the link. `monitor` only proves STM32 → Pi; the STM32 also has to decode the Pi's commands. Its STATE packet echoes the sequence number of the last command it decoded (`echo=` in `monitor`, `rtt` in the GUI header). If `echo` stays the same, or `rtt` shows `—`, the STM32 hears nothing: check Pi pin 8 (GPIO14 TXD) → PA10.

The GUI's Messages panel says why an arm was refused or failed:

- `arm ignored: IMU not detected`: the STM32 reports no good MPU6050 reading (flag `0x04` missing). Check the IMU wiring on PB12/PB13; the STM32 never arms without it.
- `arm ignored: the STM32 is not receiving the Pi's commands`: see above.
- `arm failed after 4 s: …`: the STM32 never reported ARMED; the message gives the likely reason.
- `STM32 angle limit / IMU fault … at X deg` right after arming: the arm is outside `ANGLE_LIMIT_MIN_DEG`..`ANGLE_LIMIT_MAX_DEG` (20°..160°), for example resting below 20°, or the IMU dropped out. Press Reset after fixing it.
- The Arm button is greyed out unless the state is DISARMED. After a FAULT (including a keypad `*` stop) press Reset first.
