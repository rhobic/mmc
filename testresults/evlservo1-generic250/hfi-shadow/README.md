# HFI shadowing the flux observer, generic250 on bench 3 (2026-12-04)

G431 fw 4 built with `--features hfi-shadow`: sensorless starts on I-f and
runs on the flux observer; the HFI tracker (carrier 1.0 V, ξ 0.12, bw 150)
shadows it, and `theta_err` is the tracker's axis less the observer's, mod π,
every tick. The observer is trusted here (it holds down to 25 rad/s el), so
this measures HFI's frame error without halls. Params: `shadow1.json` (speed
steps, omega_accel 600), `shadow2.json` (steady, sl_handoff 35).
`xsat_fit.py` bins the error by i_q.

## Steady runs (`steady_*.csv`, i_q ≈ friction)

| Speed | i_q | HFI − observer |
|---|---|---|
| +6 / +10 / +16 Hz el | +1.36 / +1.43 / +1.52 A | −0.149 / −0.177 / −0.163 rad |
| −6 / −10 / −16 Hz el | −1.37 / −1.42 / −1.53 A | +0.109 / +0.240 / +0.212 rad |

Independent of speed (38–100 rad/s el), odd in i_q: **≈ −0.12 rad el per A
while turning**, no offset. Per-sample spread ~0.35 rad (1 kHz samples).
The speed-step runs (`runA/B/C`) agree at steady state and show larger errors
(0.8–1.5 rad) during the fast steps above ~130 rad/s el.

## What it means for the HFI start (`../hfi/`)

- With `hfi_xsat` 0.12 (the measured value) the HFI start runs at 5 Hz el on
  1.5–1.9 A, the observer's own friction current (`../hfi/start9_*`): the
  running frame is right. Starts that fail are polarity, plus a handover to
  the observer at `sl_handoff` 50 that the overshoot reached.
- At standstill the tracker's angle moves much more with i_q: −0.5…−0.6 rad
  by ~1 A before breakaway (`../hfi/start11_1`), so the frame there is far
  off and break-away needs a much larger correction (why `hfi_xsat` 1.05
  "worked" for starts). Cause not known: standstill cross-saturation
  differing from the running one, or the rotor moving in the gearbox's
  backlash.
- A motion check of the polarity (tracker travel against the sign of i_q;
  built and tested in simulation, then removed) was fooled by exactly that
  standstill drift: 7 of 8 bench starts flipped a right polarity and ran away
  backwards (`../hfi/start11_*`, freewheel direction, tripped or stopped at the
  capture's end).

Saturation polarity is unreadable on this motor (~2 % contrast), so a
standstill start needs another polarity source; the hub's halls are the
straightforward one, and with them HFI (or hall FOC) covers the low end and
the observer the rest.
