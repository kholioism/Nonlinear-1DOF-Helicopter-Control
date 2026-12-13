# 1-DOF Helicopter control framework

The STM32 Blue Pill does everything on the rig: MPU6050 reading, gyro calibration, the angle filter (with motor-aware gyro-only fusion), ESC PWM and all safety cuts. The Raspberry Pi 4B only computes the SMC from the angle and rate the STM32 sends, and sends back the ESC pulse. It also serves the web GUI and writes the logs.

The Pi side exists twice: in Python (`pi/heli`, used for development and the simulations) and in C with POSIX threads (`pi_c/`, the version the course asks for). Both read the same config files, write the same logs and give the same controller outputs. The web GUI can run either one (`--core c` for the C program). See [pi_c/README.md](pi_c/README.md).

Angle convention everywhere: **θ = 0° with the arm hanging straight down, 90° = horizontal**, increasing as the propeller end rises. Model: J θ̈ = L·Fmax·q² − Mg·sin θ − b·θ̇.

```
 ┌──────────────── Raspberry Pi 4B ───────────────────────────────┐        ┌──── STM32F103 Blue Pill (main.c) ───┐
 │  GUI process (any core)          control process (CPU3, FIFO)  │  UART  │  100 Hz tick                         │
 │  http://pi:8080  ◄─SSE──  Hub ◄── telemetry ── ControlLoop ────┼◄──────►│  MPU6050 (soft I²C PB12/PB13)        │
 │  buttons / gains ───────────────► commands ──►  θ, θ̇ → SMC     │ 115200 │  bias cal + complementary filter     │
 │                                                 → supervisor   │  COBS  │  ESC PWM 50 Hz (PA0)                 │
 │                                                 → logs/*.csv   │  +CRC  │  arming, watchdog, angle limit       │
 └────────────────────────────────────────────────────────────────┘        └──────────────────────────────────────┘
```

- **The STM32 sets the timing.** Each state packet triggers exactly one control cycle on the Pi, so Linux jitter delays the computation but never piles up.
- **The simulated plant uses the same interface as the STM32 link.** It runs the nonlinear model with a deliberate parameter mismatch and copies the firmware's angle output, arming, watchdog and PWM ceiling. Everything (SMC, GUI, safety) can be tested without hardware.
- **Only two dependencies:** `pyserial` and `pyyaml`. The GUI uses the Python standard library and runs in any browser, including on your phone.

## Layout

```
pi/heli/protocol.py        packet format (mirrors firmware/include/protocol.h)
pi/heli/plant.py           SerialPlant (STM32) and SimPlant (model + emulated firmware)
pi/heli/estimator.py       STM32 θ/θ̇ → SI units (or the Pi-side filter modes), motor-speed observer x3
pi/heli/controllers/       smc.py (your law), sta.py (super-twisting SMC), pid.py (baseline), manual.py (open loop)
pi/heli/reference.py       const/square/sine setpoints + 3rd-order prefilter (r, r', r'', r''')
pi/heli/runtime.py         control loop + safety state machine
pi/heli/gui/               web server + single-page GUI
pi/config/default.yaml     all parameters; put your changes in config/local.yaml
pi/tools/plot_log.py       plot one or more runs
pi/tools/fit_static.py     thrust calibration from manual-mode steps
pi/tests/                  protocol + closed-loop tests (pytest)
pi_c/                      the Pi controller in C with POSIX threads (heli_ctl); see pi_c/README.md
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

# the C controller (gcc + make)
make -C ../pi_c
../pi_c/build/heli_ctl --sim                  # console: arm, start, r 90, push 0.4, quit
python -m heli gui --sim --core c             # same GUI, control loop in C
make -C ../pi_c test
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
   For the C controller: `make -C pi_c`, then `cd pi && sudo python -m heli gui --core c -c config/local.yaml`, or `sudo pi_c/build/heli_ctl -c pi/config/local.yaml` without the GUI.
4. Optional: add `isolcpus=3` to `/boot/firmware/cmdline.txt` so nothing else runs on the control core.

## Wiring

See [docs/wiring.md](docs/wiring.md). In short: Pi pin 8 → PA10, pin 10 ← PA9, common GND, Pi 5 V → Blue Pill 5 V; MPU6050 on PB12 (SCL) / PB13 (SDA); ESC signal on PA0; armed LED on PB2.

## Firmware

```bash
cd firmware
pio run -t upload        # ST-Link: SWDIO, SWCLK, GND (3.3V only if the board is not powered)
```

`src/main.c` is bare-metal CMSIS (PlatformIO `framework = cmsis`), built from Khalid's working bench firmware with the Pi link added (USART1 by interrupt, COBS + CRC). It compiles and links with arm-none-eabi-gcc 13 for the STM32F103C8 (about 11 KB flash) but has not yet been flashed to the rig. STM32CubeIDE works too: make an empty STM32F103C8 project and copy `src/main.c` and `include/protocol.h`.

Settings at the top of `main.c`: `ANGLE_OFFSET` and `IMU_DIRECTION` (your mounting calibration), `PWM_MIN_US`/`PWM_MAX_US` (1080 / 1350), `ANGLE_LIMIT_MIN_DEG`/`MAX_DEG` (20° / 160°), `MOTOR_ENABLE` (0 = dry run).

There is no keypad or LCD. Stop the motor with **Disarm** (or Space) in the GUI, `disarm` or Ctrl-C in the C controller, or the E-stop switch in the ESC power line. The STM32 also cuts the motor by itself on a lost link (100 ms), an angle outside 20–160° or an IMU failure.

## Bring-up checklist (do these in order; propeller OFF until step 5)

1. **Link check:** power up with the arm still (the STM32 calibrates the gyro for about 6 s), then run `python -m heli monitor`. You should see about 100 packets/s, `crc_err` staying at 0, and flag `0x04` (IMU ok).
2. **Angle check:** with the arm hanging down the GUI shows about 0° (or the lower stop angle); held level it shows 90°. If not, fix `ANGLE_OFFSET` / `IMU_DIRECTION` in `main.c` and reflash. Lift the arm by hand: θ must increase and θ̇ must be positive.
3. **Stop check:** arm with the propeller off, then press Disarm and check the ESC goes back to 1000 µs.
4. **ESC:** in manual mode, raise `u` slowly with the prop off and note the pulse where the motor starts. That value is `esc.us_min` (and `PWM_MIN_US`). `esc.us_max` must stay at or below `PWM_MAX_US` (1350).
5. **Thrust map (prop on):** keep the GUI open and be ready to press Space (Disarm). In manual mode, step `u` by about 0.02 and wait about 3 s each step. Then run `python tools/fit_static.py logs/<run>_manual.csv`, which fits sin θ = c·u² and gives `Fmax = c·Mg/L` (thrust at `us_max`). Update `model.Fmax`.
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
- **`switch` (sat | tanh | power):** the switching function multiplying −k/G. `sat(s/φ)` is the boundary layer, `tanh(s/φ)` is smooth everywhere (φ ≈ 7 behaves like sat with φ = 10), and `power` is the power-rate reaching law k·|s/φ|^α·sgn(s) (Gao and Hung), which pushes hard far from s = 0 and gently near it (α ≈ 0.7; below 0.5 the steep slope at s = 0 amplifies noise). Tested in simulation, all three hold and reject a push about equally well with the defaults.
- **`e_max_deg`:** clamps the angle error inside s. Without it, a 25° downward push asks for λ²·25° and the motor goes to full thrust. The motor can only brake through gravity (at its floor it still makes thrust and spins down slowly), so the arm then flies past the setpoint. With the clamp on, the arm returns at about λ·e_max/2 deg/s, for example 25 deg/s with λ 10 and e_max 5, and the weak braking can stop it. In a simulation fitted to the 13 Dec push logs, e_max 5 cut the overshoot after a ~25° push from about +20° to +3–5° and stopped the run-away to the top stop. Holds and small errors are unchanged.
- **`x3_min`:** keeps G away from 0 (your controllability condition x3 ≠ 0). Below x3_min only the feedback shrinks (by x3/x3_min), and the hover feed-forward stays exact. Lower angles need less throttle, so the loop gain rises there. If u chatters at low angles but not at high ones, set x3_min to the hover throttle of your highest angle (about 0.38 on the rig at 70°/110°). Every lower angle then gets the same loop gain.
- **Defaults (13 Dec, tuned in a rig-like simulation):** λ = 5, k = 100, φ = 10, ki = 15, x3_min = 0.25, acc_meas = 0, u_lpf_hz = 10, switch = sat. The simulation used true Fmax 3.64 N against the model's 2.8 N, a motor 1.6–3.5× slower than modelled, 20–70 ms extra delay and ±150 deg/s² noise on θ''. The arm holds 70–115° with 0.0° mean error, and a 0.4 N·m push for 0.3 s peaks at 11–17°. The 9 Dec defaults (λ = 3, k = 40, φ = 4, ki = 8, acc_meas = 1) are what `tests/` pins where it reproduces older rig cases.

### Big setpoint steps from the stop (`reference.max_lead_deg`)

The setpoint goes through a 3rd-order prefilter, ω_r³/(s + ω_r)³ (GUI "prefilter ω", `reference.bandwidth_rad_s`). It gives the SMC a smooth r with r′, r″ and r‴, so s doesn't jump by λ²·Δr on a step. When the arm starts from the 40° stop, it can't move until the motor has spun up. Meanwhile the filtered r keeps moving, the error grows, and the arm launches and overshoots. On the rig, 40 → 110° with ω_r = 4 went past 135°. `max_lead_deg` (default 10) clamps the prefilter target to within that many degrees of the measured angle, so r waits for the arm. The clamp only acts until the arm first reaches a new setpoint, after Start or after a setpoint change. During a hold, a push or a hand holding the arm doesn't drag the setpoint along. On 13 Dec, holding the arm at 151° pulled r from 110° up to 129°. In a rig-like simulation, 40 → 110°/125° steps overshoot by less than 3° with ω_r = 2 and `max_lead_deg` 10–15, instead of 10–25° with ω_r = 4 and no clamp. `liftoff_bandwidth_rad_s` (default 2) caps the prefilter only until the arm first reaches the setpoint after Start, so the normal `bandwidth_rad_s` (default 3) can be faster for steps while flying: a 20° square-wave step settles within 1° in about 2 s at 3–4 rad/s, with less than 0.5° overshoot.

**Sine tracking (`reference.exact_sine`, default on):** prefiltering the whole sine shrinks and delays it (period 8 s at ω_r = 2: 81 % amplitude and 1.4 s late, ~7° rms error against the sine you asked for). With `exact_sine`, only the centre goes through the prefilter, and the sine is added with its exact r′, r″ and r‴, which the SMC uses as feed-forward. In simulation that gives 0.2° rms at an 8 s period and 0.5° at 4 s.

### Smooth motor command (chattering)

On the rig (13 Dec) the jitter in u came mostly from the **measured θ''** (`acc_meas`), not from sgn(s). θ'' is a derivative of the vibrating gyro signal, and the law multiplies it by about (2λ + k/φ)/G inside both s and −F/G. With ±150 deg/s² of noise on θ'' in simulation, u jumps about 17 µs per tick at `acc_meas` 0.5, and about 0.5 µs at `acc_meas` 0. In order of effect:

1. **`acc_meas: 0`** uses the model's θ''. The integral term `ki` (keep it at 10–20 with λ = 4–6) removes the offset that a wrong Fmax would otherwise cause.
2. **`u_lpf_hz`** is a first-order low-pass on u (smc and sta). 10 Hz removes most of the remaining jitter with little added lag. Below about 5 Hz the extra lag starts to hurt push recovery.
3. **Wider `phi` with lower λ** lowers the gains that multiply the noise, at the cost of a larger deviation when the rod is pushed.
4. **Super-twisting (`sta` controller)** is a second-order SMC: u = (−F + w)/G, w = −k1·√|s|·sgn(s) + v, v' = −k2·sgn(s). w is continuous, so u never bang-bangs between rails, and a small linear zone `phi` around s = 0 keeps √|s| from amplifying noise. In simulation it recovers from pushes about as well as the tuned smc, but it oscillates sooner if the real motor lag or delay is larger than modelled. Start from its defaults.

Tested in a rig-like simulation (true Fmax 3.64 N vs model 2.8, motor 1.6–3.5× slower than modelled, 20–70 ms extra delay, ±150 deg/s² noise on θ''): smc with λ 5, k 100, φ 10, ki 15, x3_min 0.25, acc_meas 0, u_lpf_hz 10 holds 70–110° with 0.0° mean error. A 0.4 N·m push lasting 0.3 s peaks at 11–17° and settles within 1° in 3–5 s, with no rail-to-rail switching.

## Logs

Every RUNNING session writes `logs/<time>_<ctrl>.csv`, one row per tick (the `alpha` column is the measured θ'' from the STM32, deg/s²). A `.json` file next to it records the full config and every live change to gains, model or setpoint. You can download both from the GUI.
