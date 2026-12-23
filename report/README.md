# Project report

**[MCTR903_1DOF_Helicopter_SMC_Report.pdf](MCTR903_1DOF_Helicopter_SMC_Report.pdf)**:
*Sliding Mode Control of a Nonlinear One-Degree-of-Freedom Helicopter
Implemented on a Raspberry Pi and an STM32 Microcontroller* (IEEE conference
format, 9 pages). Course project for MCTR903 Advanced Mechatronics
Engineering, German University in Cairo, Winter 2026.

Contents: system model (equations of motion, equilibria, controllability,
observability, parameters), the Simulink model, the input-output linearizing
sliding mode controller and the controller as implemented on the rig, the
supervisory state machine (states and transitions), simulation results, and
the hardware experiments (timing of the C program, hold accuracy, push
rejection, lift-off).

## Files

| Path | What it is |
|---|---|
| `MCTR903_1DOF_Helicopter_SMC_Report.pdf` | the final report |
| `heli_report.tex` | LaTeX source |
| `figures/` | every plot in the report (PNG) |

## Building the PDF

The source uses the standard `IEEEtran` class, which ships with TeX Live,
MiKTeX and Overleaf. From this folder:

```bash
pdflatex heli_report.tex
pdflatex heli_report.tex   # second pass for the cross-references
```

On Overleaf, upload `heli_report.tex` together with the `figures/` folder.

## Where the figures come from

- `fig_openloop.png`, `fig_simulink_smc.png`, `fig_sliding_conv.png`: the
  equations of the Simulink model (`../simulink/SMC_tanh.slx`) integrated in
  Python.
- `fig_sil.png`, `fig_fsa_sim.png`: the C controller (`../pi_c`) run against
  its built-in plant emulator (`heli_ctl --sim`).
- `fig_exp_push.png`, `fig_exp_liftoff_c.png`, `fig_exp_sliding.png`: logs
  recorded on the rig on 13 and 14 December 2026.
