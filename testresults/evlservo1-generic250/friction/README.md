# Friction map, generic250 on bench 3, no load (2026-12-04)

G431 fw 10, tuned_v2 (HFI off, `sl_handoff` 50, iq_limit 3), 22 V. Each run:
`capture --drive sl --amp 3 --hz=N --duration 9`; `fmap.py` takes mean i_q and
speed over the last 3 s of the drive. Negative speeds overrun the freewheel
clutch (the motor and gearbox turn, the shell does not).

| Speed [rad/s el] | ±25 | ±38 | ±75 | ±157 | ±377 |
|---|---|---|---|---|---|
| i_q forward [A] | 1.37 | 1.37 | 1.47 | 1.66 | 2.11 |
| i_q reverse [A] | — | 1.39 | 1.46 | 1.66 | 2.12 |

- **i_q = 1.30 A + 2.19 mA per rad/s el**, linear, the same both ways: the drag
  is the motor and gearbox; the shell bearing and the overrunning clutch add
  nothing measurable. At the rope (≈14 N/A, before gear losses) that is
  ≈19 N + ≈0.3 N per cm/s.
- No rise in friction at low speed down to 25 rad/s el, so the HFI runs that
  needed ~2 A at 15–25 rad/s el (`../lowspeed-hb/`) were losing torque to the
  frame, not to friction.
- **Sensorless floor ≈ 25 rad/s el** (≈5 cm/s of rope) for the observer too:
  3, 2.5, 2 and 1.5 Hz el fault (speed scatter ±20 rad/s el).

Regen caution until a brake resistor is fitted: the rotor at 377 rad/s el
holds ≈4.6 J (J 6.5e-3 kg·m² at the motor); dumped into the 330 µF link that
would be far past the 60 V trip. Friction alone decelerates it at
≈450 (low speed) to ≈750 rad/s² el (377 rad/s el), so a speed ramp (`omega_accel`) slower than that never
regenerates; don't command faster decelerations, or a negative torque, before
the resistor is in.
