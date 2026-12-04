# Low speed by hand-back, generic250 on bench 3 (2026-12-04)

Sensorless without halls: I-f start, flux observer, then the observer hands
back to HFI below 0.45·`sl_handoff` (`hfi_pol_n` 0: no polarity read; the
tracker starts on the observer's angle). Every run: `capture --drive sl
--amp 3 --hz 15 --step-hz N --duration 16` (step at 9.6 s), 22 V,
iq_limit 4.5 A. Each `*.json` is the RAM param set on top of tuned_v2.
State 6 = on HFI, 8 = stall/lock-up or runaway trip.

## Result

**5 Hz el (31.4 rad/s el, ~6.8 shell rpm) holds on 1.36 A**, the running
friction current (`fw10acc30_to5a/b`, `hb_acc30.json`). **4 Hz el and below
do not hold**: the hub sticks around 15–20 rad/s el and from standstill no
setting tried breaks it free on HFI. The flux observer alone held 25 rad/s el
(`../lowspeed_h25_w25.csv`), so on this hub HFI does not yet extend the range.

## What went wrong, in order, and what fixed it

| Runs | fw | Failure | Fix |
|---|---|---|---|
| hb50_to1/2 | 6 | tracker slips half a turn, hub runs backwards at −273 rad/s el under the q limit, no trip | **runaway trip** (fw 7): \|w − ref\| > 0.5·sl_handoff + \|ref\| for 0.2 s |
| fw7_to3*/to2* | 7 | trip fires right (at −96 rad/s el). Cause: right after the hand-back the fresh tracker's speed reads high, the speed PI cuts q to ~0.5 A (friction 1.35), hub brakes into stiction | **settle hold** (fw 8): speed loop frozen and q held 0.15 s, then bumpless resume |
| fw8_to3* | 8 | held q was the observer's ramp-down q (0.86 A), below friction: stick-slip; 1/2 held 18.9 rad/s el on 1.70 A | **hold ≥ `sl_fric`** (fw 9), `sl_fric` 1.3 |
| fw9_to3* | 9 | hand-back now clean (20–35 rad/s el on 1.2–1.5 A for 0.6 s); then hub sticks, q climbs past ~2.5 A at standstill, frame lost (standstill drift ~−0.5 rad/A vs −0.12 turning), runs backwards, runaway trip | **`hfi_xsat0`/`hfi_xsat_w`** (fw 10, nvparam v18): correction blends to a standstill gain below a speed |
| fw10_to3* (xsat0 0.5) | 10 | 2/3 stuck at 4.5 A without reversing (stall trip), 1/3 reversed | — |
| fw10x1_to3* (xsat0 1.0) | 10 | reverses: over-turned frame | — |
| fw10acc30_to3*/to4* | 10 | `omega_accel` 30: q never below friction, yet the hub decelerates on ~2 A and sticks at ~15 rad/s el | open |

Other tries: `hfi_xsat` 0.3 / 0.5 alone (`xs*_to3`): 0.3 trips; 0.5 holds
18 rad/s el but on 4.2 A (wrong-frame equilibrium). `sl_fric` 1.3 without
the hold (`fric1.3_to3*`): +1.3 A bump at the hand-back, PI over-reacts,
worse.

## Open question

Below ~25 rad/s el the hub decelerates on ~2 A, more than running friction.
The no-load friction map (`../friction/`) shows no rise in friction down to
25 rad/s el (1.37 A), so the frame is the likelier cause; below 25 it is
untested (the flux observer faults there too). Position truth (halls, or the
camera on the hub sticker) would settle it.
