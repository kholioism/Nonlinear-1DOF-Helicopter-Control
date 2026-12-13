# 1-DOF Helicopter control framework

The STM32 Blue Pill does everything on the rig: MPU6050 reading, gyro calibration, the angle filter (with motor-aware gyro-only fusion), ESC PWM, keypad, LCD and all safety cuts. The Raspberry Pi 4B only computes the SMC from the angle and rate the STM32 sends, and sends back the ESC pulse. It also serves the web GUI and writes the logs.

Angle convention everywhere: **θ = 0° with the arm hanging straight down, 90° = horizontal**, increasing as the propeller end rises. Model: J θ̈ = L·Fmax·q² − Mg·sin θ − b·θ̇.

```
 ┌──────────────── Raspberry Pi 4B ───────────────────────────────┐        ┌──── STM32F103 Blue Pill (main.c) ───┐
 │  GUI process (any core)          control process (CPU3, FIFO)  │  UART  │  100 Hz tick                         │
 │  http://pi:8080  ◄─SSE──  Hub ◄── telemetry ── ControlLoop ────┼◄──────►│  MPU6050 (soft I²C PB12/PB13)        │
 │  buttons / gains ───────────────► commands ──►  θ, θ̇ → SMC     │ 115200 │  bias cal + complementary filter     │
 │                                                 → supervisor   │  COBS  │  ESC PWM 50 Hz (PA0), keypad, LCD    │
 │                                                 → logs/*.csv   │  +CRC  │  arming, watchdog, angle limit, *    │
 └────────────────────────────────────────────────────────────────┘        └──────────────────────────────────────┘
```

- **The STM32 sets the timing.** Each state packet triggers exactly one control cycle on the Pi, so Linux jitter delays the computation but never piles up.
- **The simulated plant uses the same interface as the STM32 link.** It runs the nonlinear model with a deliberate parameter mismatch and copies the firmware's angle output, arming, watchdog, keypad and PWM ceiling. Everything (SMC, GUI, safety) can be tested without hardware.
- **Only two dependencies:** `pyserial` and `pyyaml`. The GUI uses the Python standard library and runs in any browser, including on your phone.

## Layout

```
pi/heli/protocol.py        packet format (mirrors firmware/include/protocol.h)
pi/heli/plant.py           SerialPlant (STM32) and SimPlant (model + emulated firmware)
pi/heli/estimator.py       STM32 θ/θ̇ → SI units (or the Pi-side filter modes), motor-speed observer x3
pi/heli/controllers/       smc.py (your law), pid.py (baseline), manual.py (open loop)
pi/heli/reference.py       const/square/sine setpoints + 3rd-order prefilter (r, r', r'', r''')
pi/heli/runtime.py         control loop + safety state machine
pi/heli/gui/               web server + single-page GUI
pi/config/default.yaml     all parameters; put your changes in config/local.yaml
pi/tools/plot_log.py       plot one or more runs
pi/tools/fit_static.py     thrust calibration from manual-mode steps
pi/tests/                  protocol + closed-loop tests (pytest)
firmware/                  bare-metal CMSIS firmware for the Blue Pill (src/main.c)
docs/protocol.md           wire format and firmware safety rules
docs/wiring.md             wiring diagram, connection list, power-up checklist
```

## Quick start (simulation; works on a laptop too)

```bash
cd pi
pip install -r requirements.txt
python -m heli gui --sim                      # open http://localhost:8080
python -m heli run --sim --deg 70 --mode square --amp 8 --seconds 30   # headless run → logs/
python tools/plot_log.py logs/<run>.csv
python -m pytest -q tests
```

In the GUI:

1. Press **Arm** (2 s ESC arming), then **Start**.
2. Change the setpoint, the profile or the gains while it runs.
3. In simulation, use the disturbance slider to push the arm and test robustness.
4. **Space** (or the red button) disarms at any time.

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

See [docs/wiring.md](docs/wiring.md). In short: Pi pin 8 → PA10, pin 10 ← PA9, common GND, Pi 5 V → Blue Pill 5 V; MPU6050 on PB12 (SCL) / PB13 (SDA); ESC signal on PA0; keypad rows PB15/PA8/PA7/PA6 and columns PA5..PA2; LCD on PB5..PB11; armed LED on PB2.

## Firmware

```bash
cd firmware
pio run -t upload        # ST-Link: SWDIO, SWCLK, GND (3.3V only if the board is not powered)
```

`src/main.c` is bare-metal CMSIS (PlatformIO `framework = cmsis`), built from Khalid's working bench firmware with the Pi link added (USART1 by interrupt, COBS + CRC). It compiles and links with arm-none-eabi-gcc 13 for the STM32F103C8 (about 11 KB flash) but has not yet been flashed to the rig. STM32CubeIDE works too: make an empty STM32F103C8 project and copy `src/main.c` and `include/protocol.h`.

Settings at the top of `main.c`: `ANGLE_OFFSET` and `IMU_DIRECTION` (your mounting calibration), `PWM_MIN_US`/`PWM_MAX_US` (1080 / 1250), `ANGLE_LIMIT_MIN_DEG`/`MAX_DEG` (20° / 160°), `MOTOR_ENABLE` (0 = dry run), `LCD_ENABLE`.

Keypad: **1** asks for 90°, **2** for 70° (the Pi takes it as the setpoint), **\*** stops the motor and latches until **Reset** in the GUI.

## Bring-up checklist (do these in order; propeller OFF until step 5)

1. **Link check:** power up with the arm still (the STM32 calibrates the gyro for about 6 s), then run `python -m heli monitor`. You should see about 100 pkt/s, `crc_err` staying at 0, and flag `0x04` (IMU ok). If it says `no packet`, follow [Link troubleshooting](docs/wiring.md#link-troubleshooting) (`python -m heli loopback` tests the Pi's UART alone, `python -m heli monitor --raw` shows the bytes).
2. **Angle check:** with the arm hanging down the GUI shows about 0° (or the lower stop angle); held level it shows 90°. If not, fix `ANGLE_OFFSET` / `IMU_DIRECTION` in `main.c` and reflash. Lift the arm by hand: θ must increase and θ̇ must be positive.
3. **Keypad:** press 1 and 2 and watch the GUI setpoint follow; press \* and check the GUI shows the keypad stop, then Reset.
4. **ESC:** in manual mode, raise `u` slowly with the prop off and note the pulse where the motor starts. That value is `esc.us_min` (and `PWM_MIN_US`). `esc.us_max` must stay at or below `PWM_MAX_US` (1250).
5. **Thrust map (prop on):** keep the GUI open and the kill key ready. In manual mode, step `u` by about 0.02 and wait about 3 s each step. Then run `python tools/fit_static.py logs/<run>_manual.csv`, which fits sin θ = c·u² and gives `Fmax = c·Mg/L` (thrust at `us_max`). Update `model.Fmax`.
6. **Motor τ and damping:** use small manual steps around balance and fit `tau_m` and `b` from the response (compare against `--sim` with your values).
7. **Hard limits:** read θ just inside each mechanical stop and put those values (with a few degrees of margin) in `ANGLE_LIMIT_MIN_DEG/MAX_DEG` in `main.c`, then reflash. Set `limits.theta_min_deg/max_deg` on the Pi a little inside them.
8. **Closed loop:** start with the SMC at the defaults and `limits.u_max: 0.9`, using small setpoint steps around 70–90°.

## Where the IMU processing runs (`sensors.imu_processing`)

| Mode | What happens |
|---|---|
| `external_angle` (default) | the STM32 sends θ (0.01°) and θ̇ (0.01°/s) from `main.c`; the Pi uses them as they are |
| `pi` | older firmware sending raw MPU6050 axes; the Pi does bias, "Zero angle", centripetal correction and the filter |
| `external_axes` | raw-unit axes already corrected by your firmware; the Pi only converts them |
| `python` | your filter in `pi/heli/user_imu.py` returns `(θ rad, θ̇ rad/s)` |

With `external_angle`, the GUI's "Zero angle" and gyro-bias buttons are disabled because the STM32 owns calibration. The motor-speed observer x3 still runs on the Pi, and both the Pi and the STM32 cut the motor if the IMU drops out.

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
