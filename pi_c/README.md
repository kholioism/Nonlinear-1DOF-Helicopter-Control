# heli_ctl: the Raspberry Pi controller in C

`heli_ctl` is the Pi side of the rig written in C (gnu11) with POSIX threads. It does the same job as the Python control process in `pi/heli`: it reads the STM32's STATE packets, runs the estimator, the safety state machine, the reference generator and the controller (`smc`, `sta` or `manual`), and sends the ESC command back. The course requires the Pi to be programmed in C with multi-threading; this is that program. The STM32 firmware is unchanged and still does all sensing, filtering and safety cuts.

It reads the same configuration files as the Python code (`pi/config/default.yaml`, then your `-c` override such as `pi/config/local.yaml`), writes the same CSV log columns, and uses the same packet definitions (`firmware/include/protocol.h`). Its controller and reference numbers match the Python classes to 1e-9 (see Tests).

## Build (on the Pi)

```bash
sudo apt install build-essential        # gcc + make, usually already there
make -C pi_c                            # -> pi_c/build/heli_ctl
```

## Run

```bash
pi_c/build/heli_ctl --sim                              # no hardware: emulated STM32 + plant
sudo pi_c/build/heli_ctl -c pi/config/local.yaml       # the rig (UART /dev/serial0, 115200)
```

`sudo` only gives the control thread SCHED_FIFO priority, CPU 3 and locked memory. Without it everything still runs at normal priority, and the program says so.

Then type commands at the prompt. A status line prints every second (`quiet` turns it off):

```
arm            2 s ESC arming on the STM32 (wait for "ESC armed")
start          close the loop (logging starts automatically)
r 110          setpoint in degrees (0 = hanging down, 90 = horizontal)
set smc.lam 10 change a gain live; set model.Fmax 4 for the model
stop           back to ARMED, motor at idle
disarm  (d)    motor off at once, from any state
quit           disarms and exits (Ctrl-C does the same)
```

Type `help` for the full list (`mode`, `bw`, `ctrl`, `u`, `params`, `log`, `save`, `push`, `reset`, `status`). `params smc` lists the smc parameters with their current values and a one-line description. `save` writes all parameters to `pi/config/local_c.yaml`, which you load with `-c`.

### With the web GUI

```bash
cd pi
python -m heli gui --core c [-c config/local.yaml] [--sim]
```

The page is the same as before, but the control loop is `heli_ctl`. The GUI process starts it with `--udp`, sends the page's buttons and gain changes to it as the same text commands, and shows its telemetry. **Save to config** writes the gains to `config/local.yaml`, as in the Python GUI. Zero angle and Gyro bias only print a note, because the STM32 does both at power-up.

### Options

| option | meaning |
| --- | --- |
| `--sim` | emulated STM32 and plant instead of the UART |
| `-c FILE` | override file loaded on top of `pi/config/default.yaml` |
| `--port DEV` | serial device (default `link.port`, `/dev/serial0`) |
| `--set KEY=VALUE` | change one parameter at start, e.g. `--set smc.lam=10` (repeatable) |
| `--udp [CMD TEL]` | accept commands on UDP 127.0.0.1:CMD and send JSON telemetry to TEL (default 5600/5601) |
| `--quiet` | no status line |
| `--fast` | (sim) run as fast as possible instead of in real time |
| `--run S --ctrl smc --deg 80 [--mode square --amp 8 --period 8]` | headless run: arm, start, run S seconds, disarm, exit |
| `--at T "CMD"` | run a command T seconds after start, e.g. `--at 15 "push 0.4"` (repeatable) |

## Threads

```
  console / udp ──cmds──►  control  ──logq──►  logger   (CSV files)
                             │  ▲
                    telq, msgs  │ newest STATE packet (mailbox)
                             ▼  │
                          status        rx (UART) ◄──► STM32 or sim thread
```

| thread | file | job |
| --- | --- | --- |
| rx | `src/link.c` | reads the UART, decodes COBS frames, checks the CRC and puts the newest STATE packet in a mailbox |
| control | `src/control.c` | one tick per STATE packet: estimator, state machine, reference, controller, COMMAND packet. SCHED_FIFO 50 on CPU 3 when allowed |
| logger | `src/logger.c` | writes the CSV rows, so a slow SD card never delays the control tick |
| status | `src/status.c` | prints messages and the status line; sends UDP telemetry for the GUI |
| console | `src/console.c` | reads typed commands |
| udp | `src/console.c` | reads commands from the GUI bridge (`--udp`) |
| sim | `src/sim.c` | (`--sim` only) emulated STM32 and nonlinear plant on the other end of a socketpair |

The threads share data only through fixed-size rings (mutex + condition variable) and the rx mailbox. Producers never block: a full ring drops the item and counts it. Only the control thread touches the controllers, the reference and the configuration; every other thread sends it text commands. The protocol counters are C11 atomics.

## Run states (the FSA)

```
DISARMED --arm--> ARMING --STM32 reports armed--> ARMED --start--> RUNNING --stop--> ARMED
ARMING / ARMED / RUNNING --disarm--> DISARMED
any armed state --fault--> FAULT --reset--> DISARMED
```

Faults: no STATE packet for `link.timeout_s`, the STM32 watchdog or angle-limit flag, the STM32 disarming on its own, the IMU lost for 10 ticks, the angle outside `limits.theta_min_deg`/`theta_max_deg` while running, or the STM32 not armed 4 s after `arm`. A fault sends the ESC to `us_off` and needs `reset`.

## Logs

Each run writes three files to `pi/logs/`:

- `<time>_<ctrl>.csv`: one row per tick, the same columns as the Python logs, so `pi/tools/plot_log.py` works on it.
- `<time>_<ctrl>.yaml`: every parameter at the start of the run. Load it again with `-c`.
- `<time>_<ctrl>.events.txt`: live changes (gains, setpoint, state changes, faults) with their time.

## Files

```
include/heli.h      configuration, model, controllers, reference, estimator (pure functions)
include/app.h       threads, rings, link, shared state
src/main.c          options, configuration, thread start-up, real-time setup
src/config.c        parameter table, YAML reader/writer, set/get by name
src/smc.c           SMC, super-twisting SMC, estimator (ports of smc.py, sta.py, estimator.py)
src/reference.c     const/square/sine reference + prefilter (port of reference.py)
src/control.c       control thread and state machine (port of runtime.py)
src/link.c          UART, COBS + CRC framing, rx thread
src/logger.c        logger thread
src/status.c        status thread, UDP telemetry
src/console.c       console and UDP command threads
src/sim.c           emulated STM32 and plant for --sim
src/util.c          rings, clocks, messages
tests/parity.c      drives the C controllers for the parity tests
tests/test_c_core.py
```

## Tests

```bash
make -C pi_c test           # or: cd pi && python -m pytest -q ../pi_c/tests
```

- The C SMC (default gains, the 23:51 rig set, power-rate, the report's law) and super-twisting controller give the same outputs as the Python classes to 1e-9 over 3000 steps. The reference generator matches too.
- `heli_ctl --sim` holds 90° within 1° and recovers from a 0.4 N·m push, with no missing log rows.
- `heli_ctl` runs against the Python STM32 emulator over a pseudo-terminal (real termios serial code), holds 80° within 1° and sees no frame errors.
- The web GUI bridge sets gains, the model and the setpoint, arms, starts and holds 80° in simulation.
