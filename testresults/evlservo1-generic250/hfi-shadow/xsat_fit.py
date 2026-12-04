"""HFI tracker angle less the flux observer's (theta_err, mod pi) against i_q,
from hfi-shadow captures on the observer (state 1). Usage: xsat_fit.py csv..."""
import sys, numpy as np
T, IQ, W, E = [], [], [], []
for f in sys.argv[1:]:
    d = np.genfromtxt(f, delimiter=',', names=True)
    m = (d['state'] == 1) & (np.abs(d['omega_est']) > 40)
    m[:np.argmax(m) + 300] = False          # settle after the handover
    IQ += list(d['i_q'][m]); W += list(d['omega_est'][m]); E += list(d['theta_err'][m])
IQ, W, E = map(np.array, (IQ, W, E))
# Circular mean of the mod-pi error in each i_q bin.
print(' i_q bin      n   err mean [rad]  spread   |w| mean')
for lo in np.arange(-2.0, 5.5, 0.5):
    s = (IQ >= lo) & (IQ < lo + 0.5)
    if s.sum() < 20: continue
    z = np.exp(2j * E[s]).mean()
    print(f'{lo:+5.1f}..{lo+0.5:+4.1f} {s.sum():5d}   {0.5*np.angle(z):+.3f}         {np.sqrt(-2*np.log(abs(z)))/2:.3f}   {np.abs(W[s]).mean():6.0f}')
z = np.exp(2j * E)
A = np.c_[np.ones_like(IQ), IQ]
ok = np.abs(E) < 1.2
c = np.linalg.lstsq(A[ok], E[ok], rcond=None)[0]
print(f'linear fit (|err| < 1.2): err = {c[0]:+.3f} {c[1]:+.3f}*i_q   -> hfi_xsat = {-c[1]:+.3f} rad/A, offset {c[0]:+.3f}')
