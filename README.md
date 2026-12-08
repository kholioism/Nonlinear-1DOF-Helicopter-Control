# 1-DOF Helicopter control framework

The Raspberry Pi 4B runs the SMC, a web GUI and the logging. An STM32 Blue Pill handles the sensors, the ESC and the hard safety limits.

```
 ┌──────────────── Raspberry Pi 4B ───────────────────────────────┐        ┌──── STM32F103 Blue Pill ────┐
 │  GUI process (any core)          control process (CPU3, FIFO)  │  UART  │  200 Hz tick                 │
 │  http://pi:8080  ◄─SSE──  Hub ◄── telemetry ── ControlLoop ────┼◄──────►│  pot (PA0, optional)         │
 │  buttons / gains ───────────────► commands ──►  sensors→est.   │ 460800 │  MPU6050 (I²C PB6/PB7)       │
 │                                                 →ref→ctrl→sup. │  COBS  │  ESC PWM 400 Hz (PA8)        │
 │                                                 → logs/*.csv   │  +CRC  │  arming, watchdog, limits    │
 └────────────────────────────────────────────────────────────────┘        └──────────────────────────────┘
```

- **The STM32 sets the timing.** Each state packet triggers exactly one control cycle on the Pi, so Linux jitter delays the computation but never piles up.
- **The simulated plant uses the same interface as the STM32 link.** It runs your nonlinear model with a deliberate parameter mismatch, adds noise, and copies the firmware's arming and watchdog behaviour. Everything (calibration, estimator, SMC, GUI) can be tested without hardware.
- **Only two dependencies:** `pyserial` and `pyyaml`. The GUI uses the Python standard library and runs in any browser, including on your phone.

## Layout

```
pi/heli/protocol.py        packet format (mirrors firmware/include/protocol.h)
pi/heli/plant.py           SerialPlant (STM32) and SimPlant (model + emulated firmware)
pi/heli/estimator.py       raw → SI units, complementary filter, motor-speed observer x3
pi/heli/controllers/       smc.py (your law), pid.py (baseline), manual.py (open loop)
pi/heli/reference.py       const/square/sine setpoints + 3rd-order prefilter (r, r', r'', r''')
pi/heli/runtime.py         control loop + safety state machine
pi/heli/gui/               web server + single-page GUI
pi/config/default.yaml     all parameters; put your changes in config/local.yaml
pi/tools/plot_log.py       plot one or more runs
pi/tools/fit_static.py     thrust calibration from manual-mode steps
pi/tests/                  protocol + closed-loop tests (pytest)
firmware/                  PlatformIO project for the Blue Pill
docs/protocol.md           wire format and firmware safety rules
docs/wiring.md             wiring diagram, connection list, power-up checklist
```

## Quick start (simulation; works on a laptop too)

```bash
cd pi
pip install -r requirements.txt
python -m heli gui --sim                      # open http://localhost:8080
python -m heli run --sim --deg -10 --mode square --amp 8 --seconds 30   # headless run → logs/
python tools/plot_log.py logs/<run>.csv
python -m pytest -q tests
```

In the GUI:

1. Wait about 2 s for the gyro bias calibration.
2. Press **Arm** (2 s ESC arming), then **Start**.
3. Change the setpoint, the profile or the gains while it runs.
4. In simulation, use the disturbance slider to push the arm and test robustness.
5. **Space** (or the red button) disarms at any time.

## Raspberry Pi setup (Raspberry Pi OS Bookworm)

1. `sudo raspi-config` → Interface → Serial Port: login shell **No**, hardware port **Yes**.
2. Add to `/boot/firmware/config.txt`:
   ```
   enable_uart=1
   dtoverlay=disable-bt
   ```
   This puts the full PL011 UART on GPIO14/15 instead of the mini-UART, whose baud rate drifts with the CPU clock. Then run `sudo systemctl disable hciuart` and reboot.
3. Install and run:
   ```bash
   pip install --break-system-packages -r pi/requirements.txt
   sudo python -m heli gui
   ```
   `sudo` is only needed for SCHED_FIFO priority. Without it the loop still runs at normal priority.
4. Optional: add `isolcpus=3` to `/boot/firmware/cmdline.txt` so nothing else runs on the control core.

## Wiring

| Blue Pill | to | note |
|---|---|---|
| PA9 (TX) | Pi GPIO15 / pin 10 (RXD) | 3.3 V on both sides, so no level shifter needed |
| PA10 (RX) | Pi GPIO14 / pin 8 (TXD) | |
| GND | Pi GND (pin 6) **and** ESC GND | common ground is mandatory |
| PA0 | pot wiper (optional) | pot ends to 3.3 V and GND (not 5 V) |
| PB6 / PB7 | MPU6050 SCL / SDA | VCC 3.3 V. Mount the IMU on the arm with one gyro axis along the pivot axis |
| PA8 | ESC signal | |

Power the Blue Pill from **either** USB, the Pi's 5 V or the ESC's BEC, never two at once.

## Firmware

```bash
cd firmware
pio run -t upload        # ST-Link: SWDIO, SWCLK, GND, 3.3V
```

This builds with STM32duino (PlatformIO `framework = arduino`). `src/main.cpp` has been compile-checked against STM32duino cores 2.9, 3.1 and the current main branch, but not yet flashed to a board. If upload stops with an idcode error, the board probably carries a clone chip; see the comment in `platformio.ini`.

If your ESC only accepts 50 Hz servo PWM, set `ESC_PWM_HZ = 50`. Expect up to 20 ms extra delay in that case.

## Bring-up checklist (do these in order; propeller OFF until step 6)

1. **Link check:** run `python -m heli monitor`. You should see about 200 packets/s, `crc_err` staying at 0, and flag `0x04` (IMU ok).
2. **Signs and axes (gyro + accel, the default):** lift the arm by hand. "accel angle" in the GUI must increase, and the gyro on `imu.axis` must go positive. If the angle moves the wrong way or barely moves, fix `sensors.accel.radial_axis/normal_axis` and their signs; if the gyro is reversed, flip `sensors.imu.sign`. The "ω gyro" trace must match the slope of the angle.
3. **Angle zero:** hold the arm horizontal (spirit level) → **Zero angle** → **Save to config**. This stores the IMU mounting tilt in `sensors.accel.zero_deg`. Measure the pivot-to-IMU distance and set `sensors.accel.r_m`.
4. **Angle check:** hold the arm at a second measured angle (protractor or phone inclinometer); "accel angle" should agree within about 1°. With a pot instead (`angle_source: pot`, `pot.fitted: true`): zero it the same way and set `deg_per_count = Δdeg / Δcounts`.
5. **ESC:** in manual mode, raise `u` slowly with the prop off and note the pulse where the motor starts. That value is `esc.us_min`.
6. **Thrust map (prop on):** keep the GUI open and the kill key ready. In manual mode, step `u` by about 0.02 and wait about 3 s each step. Then run `python tools/fit_static.py logs/<run>_manual.csv`, which gives `Fmax = c·Mg/L`. Update `model.Fmax`.
7. **Motor τ and damping:** use small manual steps around balance and fit `tau_m` and `b` from the response (compare against `--sim` with your values).
8. **Set the hard limits:** read "accel angle" just inside each mechanical stop and put those values (minus a few degrees of margin) in `ACC_LIMIT_MIN_DEG/MAX_DEG` in `main.cpp`, then reflash. With a pot, use `USE_POT_LIMIT = true` and `POT_LIMIT_MIN/MAX` instead.
9. **Closed loop:** start with the SMC at the defaults and `limits.u_max: 0.9`, using small setpoint steps.

## Using your own IMU calibration and filtering

If you already calibrate and filter the MPU6050 yourself, set `sensors.imu_processing` in `config/local.yaml` so nothing is applied twice:

| Your code | Where it goes | Set |
|---|---|---|
| Corrects the raw axes (bias, tilt, low-pass) and keeps raw units, 8192 LSB/g and 65.5 LSB/(°/s) | `userImu()` in `firmware/src/main.cpp`, `IMU_OUTPUT_ANGLE = false` | `imu_processing: external_axes`, plus the `sensors.accel` / `sensors.imu` axes and signs |
| Computes θ and θ̇ itself | `userImu()`, `IMU_OUTPUT_ANGLE = true`; write `accel[0] = θ` in 0.01°, `gyro[0] = θ̇` in 0.01°/s | `imu_processing: external_angle` |
| Runs on the Pi in Python | `pi/heli/user_imu.py`, `process()` returns `(θ rad, θ̇ rad/s)` | `imu_processing: python` |

In all three, the Pi skips its gyro-bias step, the "Zero angle" offset, the centripetal correction and the complementary filter, and uses your θ and θ̇ as they are. θ = 0 is horizontal, positive is propeller end up. The motor-speed observer still runs, and the IMU-dropout cut still works on both the Pi and the STM32.

## SMC notes (`pi/heli/controllers/smc.py`)

The code implements your derivation from *Advanced Project Closed Loop SMC*: s = ë + 2λė + λ²e, then u = −F/G − (k/G)·sgn(s).

- **Sign slip on page 10:** the expanded law there starts with **+F/G**. From ṡ = F + Gu = −k·sgn(s) it must be **−F/G**, which is what page 9 has. The code uses −F/G.
- **Moving setpoints:** the code handles them by using r′, r″ and r‴ from the prefilter. With a constant setpoint, this reduces exactly to your formula.
- **ë comes from the model** (x3 is estimated, not measured). An 8 % thrust error alone gives about a 20° steady-state offset in simulation. The optional integral term `ki` removes it; set `ki = 0` and `phi = 0` to run the exact law from your report. Keep `ki < 2λ³`, which is the Routh condition.
- **`phi` (boundary layer):** replaces sgn(s) with sat(s/φ), so the ESC isn't fed chattering.
- **`x3_min`:** keeps G away from 0 (your controllability condition x3 ≠ 0).
- **Simulated defaults:** λ = 3, k = 40, φ = 4, ki = 8. With +10 % J, +30 % b, −8 % Fmax and +15 % τ, the arm tracks with 0.0° steady-state error. A 0.15 N·m push (13 % of gravity torque) causes a 15° peak deviation. Stiffer settings (λ = 4, k = 80, ki = 20) cut that peak to 8° but react more to noise and delay. Tune on the real rig.

## Logs

Every RUNNING session writes `logs/<time>_<ctrl>.csv`, one row per tick. A `.json` file next to it records the full config and every live change to gains, model or setpoint. You can download both from the GUI.
