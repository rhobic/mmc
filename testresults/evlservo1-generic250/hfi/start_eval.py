"""Score HFI starts: unwrapped theta_est travel while driving, final state."""
import sys, numpy as np
for f in sys.argv[1:]:
    d = np.genfromtxt(f, delimiter=',', names=True)
    m = d['state'] == 6
    th = np.unwrap(d['theta_est'][m]); t = d['t'][m]
    run = d['iq_ref'][m] != 0
    trav = th[-1] - th[run][0] if run.any() else 0
    dur = t[-1] - t[run][0] if run.any() else 0
    print(f"{f.split('/')[-1]:14s} run {dur:4.1f} s  travel {trav:+7.1f} rad el ({trav/dur if dur else 0:+6.1f} rad/s)  "
          f"mean iq {d['i_q'][m][run].mean():+.2f}  w_est {d['omega_est'][m][run].mean():+6.1f}  end state {int(d['state'][-5])}")
