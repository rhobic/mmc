# generic250 hub motor (winch-hub) on bench 3 (EVLSERVO1)

LY-36V250W 36 V 250 W geared front hub, 4.5:1 with a freewheel clutch. It is
the motor of `../winch-hub`. Session log: `docs/PROGRESS.md` sessions 51–52.

## ⚠ Drive direction (critical for the winch)

- **The motor drives the shell CLOCKWISE, looking at the side the wires come
  out of the motor.** In the other direction the freewheel overruns: the motor
  spins but puts no force on the shell. Clockwise from the wire side is the
  only wind-in direction. Measured by the user at the bench, 2026-12-04.
- **Phase wiring: blue = U, green = V, yellow = W** (rewired 2026-12-04 so
  positive is wind-in). With that mapping the clockwise drive is a
  **positive** speed command. The captures in this folder were all taken on
  the first wiring (blue U, yellow V, green W), where wind-in was negative:
  their `jf2_rev_*` runs are the drive direction. Swapping any two phase wires
  flips the sign, so after any rewiring check the sign again with a low-current
  run before rope goes on.
- The cable exits on the side opposite the brake disc, so clockwise from the
  wire side is anticlockwise seen from the disc side (the winch fits its printed
  CW sleeve end for end).
- The same note is in `../winch-hub/docs/STATUS.md` and its `CLAUDE.md`.

## Measured

| Quantity | Value | Source |
|---|---|---|
| R, L per phase | 0.096 Ω, 31 µH | `profile.json` (R/L probe at 0.3/0.6 V) |
| ψ | 15.3 mWb | `handspin_bemf.json` (Rigol U−V, stage off) |
| Pole pairs | 10 | camera on the shell (`cam/README.md`): gear ratio 4.43:1 at p = 10; p = 12 would need 3.69:1 |
| Gear ratio | 4.43:1 measured (nameplate 4.5) | `cam/`: shell 40.7 rpm at 30 Hz el, 54.2 rpm at 40 Hz el |
| J at the motor | ≈ 6.5×10⁻³ kg·m² | `jf2_*.csv` (same forward and reverse: motor + gearbox) |
| Drag | i_q = 1.35 A + 2.3 mA per rad/s el | `jf2_*.csv` |
| Break-away | ≈ 3 A i_q in I-f | `if_*.csv` |

Working drive settings (persisted on the board, fw 2): `tuned_v2.json`
(iq_limit 3 A, omega_accel 120, sl_handoff 50, v_dead 0, cur_bw 2500, speed kp 0.071 /
ki 0.44). The panel opens with the drive-direction preset at
`http://127.0.0.1:8484/?mode=sl&amp=3&hz=30` (positive = wind-in on the new wiring).
