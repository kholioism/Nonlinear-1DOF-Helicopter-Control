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
