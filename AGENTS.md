# Offroad RL Project Rules

Goal: Build a reproducible off-road vehicle longitudinal-control benchmark.

1. Build a minimal working system before adding features.
2. Never simulate vehicle dynamics by prescribing pose or speed silently.
3. Validate every physical component with a simple test.
4. Keep training and evaluation separate.
5. Store vehicle and experiment parameters in configuration files.
6. Save simulator versions, seeds, logs and raw results.
7. Change one independent experimental factor at a time unless explicitly testing interactions.
8. Do not treat contact friction settings as validated real tire-soil adhesion.
9. Preserve a known-working version before major modifications.
10. Document assumptions, limitations and test failures.

Implementation order:
Simulator → vehicle → flat/slope scenes → PID → Gym interface → SAC → mismatch → randomization → Sim-to-Sim.