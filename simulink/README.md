# Simulink models

Saved with MATLAB **R2026a**. They need Simulink and Simulink Control Design
(for the *Sliding Mode Controller (Reaching Law)* block).

| File | What it is |
|---|---|
| `SMC.slx` | The original model: helicopter plant (MATLAB Function block + integrator) closed with the Simulink Control Design *Sliding Mode Controller (Reaching Law)* block in tracking mode, C = [4; 4; 1], constant-rate reaching law η = 50, **saturation** boundary layer Φ = 0.2. |
| `SMC_tanh.slx` | The same model with the boundary layer set to **Hyperbolic Tangent** (Φ = 0.2). This is the version described in the report. Only the boundary-layer option differs from `SMC.slx`. |

How to run: open either file, press **Run**, and move the dashboard slider to
change the setpoint. Scopes and displays show the states (θ, θ̇, q) and the
command u. The plant starts at θ = −45° with the motor stopped.

## Angle convention

The models measure the arm angle **from the horizontal** (gravity term with
cos θ). The report, the firmware and the Pi code measure it **from the
hanging position** (0° = arm straight down, 90° = horizontal, gravity term
with sin θ). To compare, add 90° to the Simulink angles: the model's initial
condition −45° is 45° on the rig scale, and its setpoints map to 135°, 90°
and 60° in the report figures.
