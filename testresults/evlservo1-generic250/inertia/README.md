# Inertia check, generic250 on bench 3 (2026-12-04)

Direct measurement of the inertia at the motor, to check the 6.5e-3 kg·m²
fitted from slow speed ramps (where the inertia term is only ~0.3 A).
fw 10, tuned_v2 + `omega_accel` 5000 (RAM only, `fast_accel.json`), 22 V.

- `step_25to60.csv`: sensorless 25 → 60 Hz el with i_q at the 3 A limit.
  `jfit.py`: 389 rad/s² el on 3.00 A, of which 1.11 A is left after the
  friction map (`../friction/`) → **J = 6.53e-3 kg·m²** at the motor. The
  fitted value stands.
- `coast_60.csv`: stage off from 60 Hz el; this board has no back-EMF sense,
  so there is no speed to fit (kept for the record).

Consequence for a cable machine: reflected to the rope through 4.43:1 and
the 70.9 mm rope radius, J·(G/r)² ≈ **25 kg** of apparent mass at the
handle (60 N per 2.5 m/s² of handle acceleration), on top of the commanded
tension. The freewheel decouples the motor when the drum is decelerated in
the pay-out direction (the motor overruns), so the full mass is felt when
the user accelerates a pull and while winding in, less when stopping a pull.
