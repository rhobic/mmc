"""Inertia from the speed step (torque balance, i_q at the limit) and, if the speed estimate survives, the coast."""
import numpy as np
KT, PP = 1.5 * 10 * 0.0153, 10
fric = lambda w: 1.30 + 2.19e-3 * np.abs(w)
d = np.genfromtxt('step_25to60.csv', delimiter=',', names=True)
t, w, iq = d['t'], d['omega_est'], d['i_q']
m = (d['iq_ref'] >= 2.95) & (w > 170) & (w < 360) & (d['state'] == 1)
a = np.polyfit(t[m], w[m], 1)[0]          # rad/s^2 el
net = (iq[m] - fric(w[m])).mean()          # A accelerating
J = KT * net / (a / PP)
print(f'step: {m.sum()} samples, accel {a:.0f} rad/s2 el, mean iq {iq[m].mean():.2f}, net {net:.2f} A -> J = {J*1e3:.2f}e-3 kg m2')
c = np.genfromtxt('coast_60.csv', delimiter=',', names=True)
off = np.where((c['t'] > 3.6) & (c['iq_ref'] == 0))[0]
print('coast: omega_est after off:', np.round(c['omega_est'][off[:200:20]], 1))
