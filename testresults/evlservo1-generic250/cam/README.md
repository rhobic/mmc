# Camera check of shell speed (2026-12-04)

C920 webcam (15 fps in this light) on the hub; a sticker on the drum passes the
camera once per shell revolution. `cam1.csv` is the drive capture (sensorless
3 A, forward = wind-in on the new wiring, 30 Hz el then 40 Hz el at 60 %);
`cam1.mp4` the video (started ~1.5 s before the capture); `sticker_passes.py`
gives the sticker-patch brightness per frame (`cam1_sticker_brightness.csv`).

| Drive (board ω̂) | Shell period | Shell speed | Motor/shell at p = 10 | at p = 12 |
|---|---|---|---|---|
| 30 Hz el (188.5 rad/s) | 1.476 s (±0.001) | 40.7 rpm | 4.43 | 3.69 |
| 40 Hz el (251.3 rad/s) | 1.106 s (±0.008) | 54.2 rpm | 4.43 | 3.69 |

Both points give the same ratio, so the sensorless estimate tracks the rotor
(no slip), and with the nameplate 4.5:1 only **10 pole pairs** fits: the gear
ratio is **4.43:1** measured (a planetary 1 + 48/14 = 4.43 would do it).
Shell speed = 1.355 rpm per Hz el = 0.0226 × ω_e [rad/s] rpm.
