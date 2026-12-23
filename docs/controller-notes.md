# Controller and configuration notes

Design notes for the Pi-side controller: which IMU processing mode to use, what each SMC option does and why it was added, and how the reference generator handles big steps and sine tracking. The final gains used on the rig are in [`pi/config/rig.yaml`](../pi/config/rig.yaml) and in Table III of the [report](../report/MCTR903_1DOF_Helicopter_SMC_Report.pdf). The defaults in `pi/config/default.yaml` are a softer starting point for a new rig.

## Where the IMU processing runs (`sensors.imu_processing`)

| Mode | What happens |
|---|---|
| `external_angle` (default) | the STM32 sends θ (0.01°) and θ̇ (0.01°/s) from `main.c`; the Pi uses them as they are |
| `pi` | older firmware sending raw MPU6050 axes; the Pi does bias, "Zero angle", centripetal correction and the filter |
| `external_axes` | raw-unit axes already corrected by the firmware; the Pi only converts them |
| `python` | a custom filter in `pi/heli/user_imu.py` returns `(θ rad, θ̇ rad/s)` |

With `external_angle`, the GUI's "Zero angle" and gyro-bias buttons are disabled because the STM32 owns calibration. The motor-speed observer x3 still runs on the Pi, and both the Pi and the STM32 cut the motor if the IMU drops out.

## SMC implementation (`pi/heli/controllers/smc.py`, `pi_c/src/smc.c`)

The code implements the input-output linearizing SMC derived in the report (Section III): s = ë + 2λė + λ²e (+ kᵢ∫e), then u = −F/G − (k/G)·ψ(s/φ). The Python class and the C file give the same outputs to 1e-9 (`make -C pi_c test`).

- **Sign of F/G:** from ṡ = F + Gu = −k·sgn(s) the law is u = **−F/G** − (k/G)·sgn(s). An early hand-written expansion of the law had +F/G; the code uses −F/G.
- **Moving setpoints:** the code handles them by using r′, r″ and r‴ from the prefilter. With a constant setpoint, this reduces exactly to the regulation law.
- **ë comes from the model** (x3 is estimated, not measured). An 8 % thrust error alone gives about a 20° steady-state offset in simulation. The optional integral term `ki` removes it; set `ki = 0` and `phi = 0` to run the textbook law with sgn(s). Keep `ki < 2λ³`, which is the Routh condition.
- **`phi` (boundary layer):** replaces sgn(s) with sat(s/φ), so the ESC isn't fed chattering.
- **`switch` (sat | tanh | power):** the switching function multiplying −k/G. `sat(s/φ)` is the boundary layer, `tanh(s/φ)` is smooth everywhere (φ ≈ 7 behaves like sat with φ = 10), and `power` is the power-rate reaching law k·|s/φ|^α·sgn(s) (Gao and Hung), which pushes hard far from s = 0 and gently near it (α ≈ 0.7; below 0.5 the steep slope at s = 0 amplifies noise). Tested in simulation, all three hold and reject a push about equally well with the defaults.
- **`e_max_deg`:** clamps the angle error inside s. Without it, a 25° downward push asks for λ²·25° and the motor goes to full thrust. The motor can only brake through gravity (at its floor it still makes thrust and spins down slowly), so the arm then flies past the setpoint. With the clamp on, the arm returns at about λ·e_max/2 deg/s, for example 25 deg/s with λ 10 and e_max 5, and the weak braking can stop it. In a simulation fitted to the 13 Dec push logs, e_max 5 cut the overshoot after a ~25° push from about +20° to +3–5° and stopped the run-away to the top stop. Holds and small errors are unchanged.
- **`x3_min`:** keeps G away from 0 (the controllability condition x3 ≠ 0). Below x3_min only the feedback shrinks (by x3/x3_min), and the hover feed-forward stays exact. Lower angles need less throttle, so the loop gain rises there. If u chatters at low angles but not at high ones, set x3_min to the hover throttle of your highest angle (about 0.38 on the rig at 70°/110°). Every lower angle then gets the same loop gain.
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
