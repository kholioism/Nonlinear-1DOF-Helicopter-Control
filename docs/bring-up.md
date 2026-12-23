# Bring-up checklist

For a freshly wired rig. Do these in order, with the **propeller off until step 5**. Commands run from `pi/` unless noted; wiring is in [wiring.md](wiring.md).

1. **Link check:** power up with the arm still (the STM32 calibrates the gyro for about 6 s), then run `python -m heli monitor`. You should see about 100 packets/s, `crc_err` staying at 0, and flag `0x04` (IMU ok).
2. **Angle check:** with the arm hanging down the GUI shows about 0° (or the lower stop angle); held level it shows 90°. If not, fix `ANGLE_OFFSET` / `IMU_DIRECTION` in `main.c` and reflash. Lift the arm by hand: θ must increase and θ̇ must be positive.
3. **Stop check:** arm with the propeller off, then press Disarm and check the ESC goes back to 1000 µs.
4. **ESC:** in manual mode, raise `u` slowly with the prop off and note the pulse where the motor starts. That value is `esc.us_min` (and `PWM_MIN_US`). `esc.us_max` must stay at or below `PWM_MAX_US` (1350).
5. **Thrust map (prop on):** keep the GUI open and be ready to press Space (Disarm). In manual mode, step `u` by about 0.02 and wait about 3 s each step. Then run `python tools/fit_static.py logs/<run>_manual.csv`, which fits sin θ = c·u² and gives `Fmax = c·Mg/L` (thrust at `us_max`). Update `model.Fmax`.
6. **Motor τ and damping:** use small manual steps around balance and fit `tau_m` and `b` from the response (compare against `--sim` with your values).
7. **Hard limits:** read θ just inside each mechanical stop and put those values (with a few degrees of margin) in `ANGLE_LIMIT_MIN_DEG/MAX_DEG` in `main.c`, then reflash. Set `limits.theta_min_deg/max_deg` on the Pi a little inside them.
8. **Closed loop:** start with the SMC at the defaults and `limits.u_max: 0.9`, using small setpoint steps around 70–90°.
