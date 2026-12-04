"""HFI start runs: steady speed (theta_est slope after 2.5 s of run), mean i_q, time at the limit, end state."""
import sys, numpy as np
for f in sys.argv[1:]:
    d = np.genfromtxt(f, delimiter=',', names=True)
    m = (d['state'] == 6) & (d['iq_ref'] != 0)
    if m.sum() < 10: print(f, 'no run'); continue
    t = d['t'][m]; th = np.unwrap(d['theta_est'][m]); iq = d['i_q'][m]
    s = t > t[0] + 2.5
    w = np.polyfit(t[s], th[s], 1)[0] if s.sum() > 5 else 0
    print(f.replace(chr(92), '/').split('/')[-1].ljust(16), f'steady w {w:6.1f}  iq {iq[s].mean():.2f} (sd {iq[s].std():.2f})  frac at limit {(iq[s] > 4.2).mean():.2f}  run {t[-1]-t[0]:.1f} s  end st {int(d["state"][-5])}')
