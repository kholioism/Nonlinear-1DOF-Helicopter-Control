# Wiring

Pin assignments come from `firmware/src/main.cpp` and the Pi UART setup in the README.
Interactive version (drag-able): [1-DOF helicopter wiring whiteboard](https://claude.ai/artifact/GqBoCxLxPLzJUHUDaCV29v)

```
 Raspberry Pi 4B                 STM32 Blue Pill                    Peripherals
 ───────────────                 ───────────────                    ───────────
 pin 2  5V          ───────────► 5V
 pin 6  GND         ──────────── GND
 pin 8  GPIO14 TXD  ───────────► PA10 RX
 pin 10 GPIO15 RXD  ◄─────────── PA9  TX
                                 3V3 ─────────────────────────────► MPU6050 VCC
                                 GND ─────────────────────────────  MPU6050 GND
                                 PB6 SCL ─────────────────────────► MPU6050 SCL
                                 PB7 SDA ◄───────────────────────►  MPU6050 SDA   (AD0 open → 0x68)
                                 3V3 ─────────────────────────────  pot end A   (optional)
                                 PA0 ADC ◄──────────────────────── pot wiper   (optional)
                                 GND ─────────────────────────────  pot end B   (optional)
                                 PA8 PWM ─────────────────────────► ESC signal
                                 GND ─────────────────────────────  ESC signal GND
                                 PC13 = on-board status LED
                                 SWD  = ST-Link (flashing)

 Battery / PSU ──► E-stop switch ──► ESC power in ;  ESC motor out (3 wires) ──► motor
 Pi power: USB-C 5V 3A supply
```

## Connection list

| From | To | Purpose |
|---|---|---|
| Pi pin 2 (5V) | Blue Pill 5V | powers the Blue Pill |
| Pi pin 6 (GND) | Blue Pill GND | common ground |
| Pi pin 8 (GPIO14 TXD) | Blue Pill PA10 (RX) | UART Pi → STM32, 460800 baud |
| Pi pin 10 (GPIO15 RXD) | Blue Pill PA9 (TX) | UART STM32 → Pi |
| Blue Pill 3V3 | MPU6050 VCC, pot end A | 3.3 V rail |
| Blue Pill GND | MPU6050 GND, pot end B, ESC signal GND | ground rail |
| Blue Pill PB6 / PB7 | MPU6050 SCL / SDA | I²C, 400 kHz |
| Pot wiper | Blue Pill PA0 | optional second angle sensor (analog) |
| Blue Pill PA8 | ESC signal | 400 Hz PWM, 1000–2000 µs |
| Battery → E-stop → ESC power | ESC → motor (3 phase wires) | motor power |

The Blue Pill has several 3V3 and GND header pins; they are all connected, so use whichever is closest.

## Before power-up

- TX goes to RX (pin 8 → PA10, pin 10 → PA9).
- Share every ground: Pi, Blue Pill and ESC signal ground.
- The MPU6050 (gyro + accelerometer) is the angle sensor. Mount it flat on the top face of the arm, chip x towards the motor, chip z up, and measure its distance from the pivot (`sensors.accel.r_m`).
- The pot is optional. If fitted: 3.3 V, never 5 V (PA0 is not 5 V tolerant), and set `sensors.pot.fitted: true`.
- One power source for the Blue Pill (Pi pin 2 here): no USB at the same time, and leave the ESC's red BEC wire unconnected.
- When flashing with the board powered from the Pi, connect only SWDIO, SWCLK and GND of the ST-Link.
- Fit a physical E-stop switch in the battery line, within reach.
- Mount the MPU6050 on the arm near the pivot, one gyro axis along the pivot axis (set `sensors.imu.axis`), I²C wires under ~30 cm.
- Route ESC/motor wires away from the I²C and UART wires.
- Check that your ESC accepts 400 Hz and 3.3 V logic (most BLHeli ESCs do); otherwise set `ESC_PWM_HZ = 50`.
