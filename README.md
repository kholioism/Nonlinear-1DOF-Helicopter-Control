# Nonlinear 1-DOF Helicopter Control

Sliding mode control of a one-degree-of-freedom helicopter: an arm on a pivot, lifted by a propeller at its tip. An **STM32 Blue Pill** reads the IMU, estimates the angle, drives the ESC and enforces every safety cut at 100 Hz. A **Raspberry Pi 4B** runs the nonlinear controller in a multi-threaded **C** program and serves a web GUI for live tuning. The repository also holds the **Simulink** model, the **IEEE-format report** and a Python version of the Pi stack with a plant simulator.

Course project for MCTR903 Advanced Mechatronics Engineering, German University in Cairo, Winter 2026.

<p align="center">
  <img src="report/figures/fig_exp_push.png" width="900" alt="Measured rig response: (a) initial gains, 1 Hz limit cycle; (b) tuned gains, Python loop, push rejected in one swing; (c) tuned gains, C program, push rejected without overshoot">
  <br><em>Measured on the rig. (a) First gains: a 1 Hz limit cycle with a bang-bang ESC command. (b), (c) Tuned gains: hand pushes of 13 to 17° are rejected in one swing.</em>
</p>

## Results

| What | Result |
|---|---|
| Simulink design, nominal model | steps 45→135°, 135→90° and 90→60° settle in 3 to 3.5 s without overshoot |
| Hold accuracy on the rig, tuned gains | 0.18 to 0.99° RMS error at 90° (C program, 3 runs), 0.21° RMS at 110° (Python loop) |
| Hold accuracy, first gains | 6.4° RMS at 110° (1 Hz limit cycle) |
| Disturbance rejection | hand pushes of 13 to 17° rejected in one swing; after a +17° push the error is within 2° in 1.75 s |
| Lift-off from the 40° rest stop to 90° | within ±2° after 8.9 s, 1.6° overshoot |
| Real-time loop (C program, 18,610 ticks) | 10.0 ms sample period for 99.4% of ticks; round trip 20.0 ms median, 20.2 ms at the 99th percentile |

All numbers and plots come from the [report](report/MCTR903_1DOF_Helicopter_SMC_Report.pdf) (Sections IV and V).

<p align="center">
  <img src="report/figures/fig_exp_liftoff_c.png" width="440" alt="C program on the rig: lift-off from the rest stop and hold at 90 degrees">
  <img src="report/figures/fig_simulink_smc.png" width="440" alt="Closed-loop simulation of the Simulink SMC design: steps settle in 3 to 3.5 s without overshoot">
  <br><em>Left: the C program lifting the arm off its rest stop and holding it level. Right: the Simulink design on the nominal model.</em>
</p>

## How it works

**Model.** Angle θ is measured from the hanging position (0° = arm straight down, 90° = horizontal, up positive). With normalized rotor speed q and command u ∈ [0, 1]:

```
J θ̈ = L·Fmax·q² − Mg·sin θ − b·θ̇          τm q̇ = u − q
```

Equilibria above the horizontal are open-loop unstable, and θ has relative degree three with respect to u.

**Controller.** An input-output linearizing sliding mode controller on a third-order surface:

```
θ‴ = f(x) + g(x)·u                         u first appears in the third derivative
s  = ë + 2λė + λ²e + kᵢ∫e,  e = θ − r      sliding variable
ṡ  = F + G·u,  F = f − r‴ + 2λë + λ²ė + kᵢe,  G = g
u  = −F/G − (k/G)·tanh(s/φ)                 reaching law with a smooth boundary layer
```

On the rig it adds integral action, a blend of measured and model acceleration, a rotor-speed floor on G, an error clamp that limits the return speed after a push (the propeller cannot pull the arm down), a 10 Hz command filter and a reference prefilter with a lift-off governor. Final gains: λ = 10, k = 250, φ = 18 (tanh), kᵢ = 67 ([`pi/config/rig.yaml`](pi/config/rig.yaml)). The reasoning behind each option is in [docs/controller-notes.md](docs/controller-notes.md).

**Supervisor.** A five-state automaton (DISARMED, ARMING, ARMED, RUNNING, FAULT) decides when the motor may run. The STM32 enforces its own lower-level one on top: 2 s ESC arming, a 100 ms command watchdog, a 20–160° angle cut and an IMU-loss cut.

**Architecture.**

```mermaid
flowchart TB
  subgraph STM32["STM32F103 Blue Pill: bare-metal C, 100 Hz"]
    IMU["MPU6050<br/>soft I2C"] --> FILT["gyro bias +<br/>complementary filter"]
    SAFE["arming, watchdog,<br/>angle cut"] --> PWM["ESC PWM 50 Hz"]
  end
  subgraph PI["Raspberry Pi 4B: C + POSIX threads"]
    RX["rx thread"] --> CTL["control thread, SCHED_FIFO on CPU 3<br/>estimator → FSA → reference → SMC"]
    CTL --> LOG["logger thread<br/>CSV per tick"]
    CTL <--> UI["status, console,<br/>udp threads"]
  end
  FILT -- "STATE: angle, rate, accel, flags" --> RX
  CTL -- "COMMAND: ESC pulse" --> SAFE
  UI <--> GUI["web GUI"]
```

The link is UART at 115200 baud with COBS framing and a CRC. Each STATE packet from the STM32 triggers exactly one control tick on the Pi, so the STM32 sets the sampling instant and Linux jitter can delay a tick but never accumulate. The threads share data only through ring buffers and a single-slot mailbox.

## Hardware

| Component | Role |
|---|---|
| Raspberry Pi 4 Model B | control law, supervisor, logging, web GUI |
| STM32F103C8 (Blue Pill) | IMU and ESC interface, 100 Hz timing, safety cut-offs |
| MPU6050 IMU on the arm | 3-axis gyroscope and accelerometer, software I²C (PB12 SCL, PB13 SDA) |
| Brushless motor, propeller and ESC | thrust; 50 Hz servo PWM on PA0, 1080–1350 µs |
| Bench supply with E-stop switch | motor power; the switch cuts the ESC supply |
| Wooden arm on a pivot stand | the plant, with a rest stop at about 40° |

Pi pin 8 (TX) → PA10, pin 10 (RX) ← PA9, common ground, Pi 5 V → Blue Pill 5 V, armed LED on PB2. Full diagram and power-up checklist: [docs/wiring.md](docs/wiring.md).

## Repository layout

```
firmware/              STM32 firmware, bare-metal CMSIS (src/main.c, include/protocol.h)
pi_c/                  Pi controller in C with POSIX threads (heli_ctl), see pi_c/README.md
pi/heli/               Python version of the Pi stack, plant simulator, web GUI server
pi/config/             default.yaml (all parameters), rig.yaml (final rig gains)
pi/tools/              plot_log.py (plot runs), fit_static.py (thrust map from manual steps)
pi/tests/              protocol and closed-loop tests (pytest)
simulink/              SMC.slx and SMC_tanh.slx (MATLAB R2026a), see simulink/README.md
report/                final report PDF, LaTeX source and figures
docs/                  wiring, packet protocol, bring-up checklist, controller notes
```

## Quick start (simulation, any Linux or macOS machine)

```bash
cd pi
pip install -r requirements.txt               # pyserial, pyyaml (matplotlib for plots)
python -m heli gui --sim                      # open http://localhost:8080
python -m heli run --sim --deg 70 --mode square --amp 8 --seconds 30   # headless run -> logs/
python tools/plot_log.py logs/<run>.csv
python -m pytest -q tests

# the C controller (gcc + make)
make -C ../pi_c
../pi_c/build/heli_ctl --sim                  # console: arm, start, r 90, push 0.4, quit
python -m heli gui --sim --core c             # same GUI, control loop in C
make -C ../pi_c test
```

In the GUI press **Arm** (2 s ESC arming), then **Start**, and change the setpoint, profile or gains while it runs. In simulation the disturbance slider pushes the arm. **Space** or the red button disarms at any time.

The simulated plant sits behind the same interface as the STM32 link. It runs the nonlinear model with a deliberate parameter mismatch and copies the firmware's angle output, arming, watchdog and PWM ceiling, so the controller, GUI and safety logic can all be tested without hardware.

## Running on the rig

**Raspberry Pi** (Raspberry Pi OS Bookworm):

1. `sudo raspi-config` → Interface → Serial Port: login shell **No**, hardware port **Yes**.
2. Add `enable_uart=1` and `dtoverlay=disable-bt` to `/boot/firmware/config.txt`, run `sudo systemctl disable hciuart` and reboot. This puts the full PL011 UART on GPIO14/15 instead of the mini-UART, whose baud rate drifts with the CPU clock.
3. Build and run:
   ```bash
   make -C pi_c
   sudo pi_c/build/heli_ctl -c pi/config/rig.yaml            # console only
   cd pi && sudo python -m heli gui --core c -c config/rig.yaml   # with the web GUI on port 8080
   ```
   `sudo` only gives the control thread SCHED_FIFO priority, CPU 3 and locked memory. Without it everything still runs at normal priority.
4. Optional: add `isolcpus=3` to `/boot/firmware/cmdline.txt` so nothing else runs on the control core.

**Firmware:**

```bash
cd firmware
pio run -t upload        # PlatformIO + ST-Link (SWDIO, SWCLK, GND)
```

STM32CubeIDE works too: make an empty STM32F103C8 project and copy `src/main.c` and `include/protocol.h`. Settings at the top of `main.c`: `ANGLE_OFFSET` and `IMU_DIRECTION` (IMU mounting), `PWM_MIN_US`/`PWM_MAX_US` (1080/1350), `ANGLE_LIMIT_MIN_DEG`/`MAX_DEG` (20°/160°), `MOTOR_ENABLE` (0 = dry run).

There is no keypad or LCD. Stop the motor with **Disarm** (or Space) in the GUI, `disarm` or Ctrl-C in the C console, or the E-stop switch. The STM32 also cuts the motor by itself on a lost link (100 ms), an angle outside 20–160° or an IMU failure.

For a new rig, follow [docs/bring-up.md](docs/bring-up.md) (link check, angle check, ESC range, thrust map, limits, first closed loop) before closing the loop.

**Logs.** Every run writes `logs/<time>_<ctrl>.csv`, one row per tick (state, θ, θ̇, measured θ̈, estimated rotor speed, reference, u and its parts, ESC pulse, s, loop timing). The C program also writes the full configuration as `.yaml` (load it again with `-c`) and the live changes as `.events.txt`; the Python loop writes a `.json` with both. Plot runs with `pi/tools/plot_log.py`.

## Report and Simulink model

- [`report/MCTR903_1DOF_Helicopter_SMC_Report.pdf`](report/MCTR903_1DOF_Helicopter_SMC_Report.pdf): system model, controllability and observability, Simulink design, controller and state machine, simulation and hardware results. LaTeX source and figures are in [`report/`](report/).
- [`simulink/`](simulink/): the plant with the Simulink Control Design sliding mode block, in a saturation and a tanh boundary-layer version. The models measure the angle from the horizontal; add 90° to compare with the rest of the project.

## Team

Khalid Waleed, Shahenda Mohamed, Aly Mahmoud, Aly Walid, Mark George and Adam ElKady, Mechatronics Engineering, German University in Cairo.

## License

Code is released under the [MIT License](LICENSE).
