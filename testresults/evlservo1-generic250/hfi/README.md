# HFI (zero-speed sensorless) on the generic250, bench 3 (2026-12-04)

G431 fw 3 (adds `hfi_pol_a`, nvparam v17), 22 V bus, iq_limit 4.5 A (user
approved for these tests), forward = wind-in (positive). Speed target 5 Hz el
(31.4 rad/s el, ~6.8 shell rpm). No position truth: halls not wired, so
"travel" is the HFI angle (`theta_est`) and success is a run that holds the
target without stalling. Scripts: `start_eval.py`, `steady.py`,
`pol_contrast.py`. Each `*.json` is the RAM param set of the run named like it.

## Saliency: strong

Standstill sweeps (`mmc-host hfi`, 0.5 V, `tools/hfi_fit.py`): ξ = 0.117–0.129
where it stood (`sweep_0.5.csv`), 0.098–0.105 after parking with 0.6 V DC at
0° el (`sweep_park0_*`; axis 16–21° from the park angle, but stiction may
leave the rotor tens of degrees short). Lq/Ld ≈ 1.25: twice motor 3's.

## Polarity: weak

Carrier response under +d vs −d pulses (`pol_a*.csv`): |contrast| ≈ 2 % at
0.6, 1.5, 2.5 and 3.5 A alike (telemetry SE 1–1.5 %); it does not grow with
the pulse current. Inverting the decision (`hfi_pol_a` < 0, `start8_*`) made
every start stick, so the normal decision is not systematically wrong.

## Cross-saturation: large

With the rotor held by stiction the tracker's angle drifts −0.45…−0.5 rad el
per A of i_q, near linear to 4.25 A (`start8_*`, `start5_2`): ~2 rad at
break-away current. Uncorrected (`start4_*`) every start drove backwards and
stall-tripped.

## Starts

| Set | Settings (on top of tuned_v2) | Result |
|---|---|---|
| start1–3 | 0.5 V, ξ 0.12; shared or soft speed gains; pol 0.6 A | trips: speed-estimate noise ±50–200 rad/s el, then stalls at break-away |
| start4 | + `hfi_pol_a` 2.5, bw 100, iq_limit 4.5 | 5/5 ran backwards (cross-saturation) |
| start5 | + `hfi_xsat` 0.45 | 0/5 break away |
| start6 | 1.0 V, `hfi_xsat` 0.65 | 5/5 forward, stick-slip, 3.7 A to turn |
| xs0.85 / xs1.05 / xs1.3 / xs1.6 | `hfi_xsat` scan | best 1.05: 31.4 rad/s el on 2.41 A |
| **start7** (`hfi7.json`) | 1.0 V, ξ 0.12, bw 100, kp/ki 0.01/0.06, xsat 1.05, pol 20 × 20 ms at 2.5 A | **4/6 hold 31.4 rad/s el on 2.4 A**; 2/6 run, then slip half a turn mid-run and stall |
| start8 | as start7, polarity decision inverted, xsat 0.45 | 0/6 |
| nx± | ξ −0.12 (tracker sign flipped, fw change since reverted) | tracker unlocked, faults |

The flux observer needs 1.41 A at 25 rad/s el (`../lowspeed_h25_w25.csv`), so at
2.4 A the HFI frame is still ~55° off.

**Correction:** `theta_est` in these HFI runs is the raw tracker angle (the
drive adds `hfi_xsat`·i_q only internally), so the "−0.45…−0.5 rad/A" above
was read with `hfi_xsat` subtracted twice; at standstill the raw drift is
still about −0.5 rad/A (`start11_1`). Measured against the flux observer
(`../hfi-shadow/`) the running frame error is only **−0.12 rad/A**.

| Set | Settings | Result |
|---|---|---|
| start9 (`hfi9.json`) | as start7, `hfi_xsat` 0.12 | 3/6 hold 32 rad/s el on **1.5–1.9 A**; 2 stop after overshooting into the observer handover (sl_handoff 50); 1 polarity wrong |
| start10 (`hfi10.json`) | + sl_handoff 200 (stay on HFI) | 1/6; one wrong-polarity start ran away backwards to −271 rad/s el and tripped OC |
| start11 | fw 5 trial: motion check of the polarity | 7/8 ran away backwards (the check was fooled by the standstill drift); removed |

Note: state 2 is overcurrent, state 8 the stall/lock-up trip.
