"""Friction map: mean i_q and speed over the steady part (state 1, last 3 s of drive) of each f_*.csv."""
import glob, numpy as np
rows = []
for f in glob.glob('f_*.csv'):
    d = np.genfromtxt(f, delimiter=',', names=True)
    on = np.where(d['iq_ref'] != 0)[0]
    if not len(on): continue
    tend = d['t'][on[-1]]
    m = (d['t'] > tend - 3) & (d['t'] < tend - 0.1)
    st = int(np.median(d['state'][m])) if m.any() else -1
    hz = float(f[2:-4])
    rows.append((hz, d['omega_est'][m].mean(), d['omega_est'][m].std(), d['i_q'][m].mean(), d['i_q'][m].std(), st, (d['state'] == 8).any() or (d['state'] == 2).any()))
rows.sort()
print('cmd Hz  w_est   (sd)   iq     (sd)  state fault')
for r in rows: print(f'{r[0]:6.0f} {r[1]:7.1f} ({r[2]:4.1f}) {r[3]:6.3f} ({r[4]:.2f})  {r[5]}  {r[6]}')
fw = [(r[1], r[3]) for r in rows if r[0] > 0 and r[5] == 1]
if len(fw) > 2:
    w, i = np.array(fw).T; c = np.polyfit(w, i, 1)
    print(f'forward fit: iq = {c[1]:.3f} A + {c[0]*1e3:.2f} mA per rad/s el')
