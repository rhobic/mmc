"""Polarity contrast of an HFI start capture: mean carrier response (hfi_d)
while the start holds +d pulses against -d pulses. Usage: pol_contrast.py csv..."""
import sys, numpy as np
for f in sys.argv[1:]:
    d = np.genfromtxt(f, delimiter=',', names=True)
    m = (d['state'] == 6) & (d['iq_ref'] == 0) & (d['hfi_d'] != 0)
    idd, h = d['i_d'][m], d['hfi_d'][m]
    hi = np.percentile(idd, 90); lo = np.percentile(idd, 10)
    pos = idd > 0.6 * hi; neg = idd < 0.6 * lo
    hp, hn = h[pos].mean(), h[neg].mean()
    se = np.hypot(h[pos].std() / np.sqrt(pos.sum()), h[neg].std() / np.sqrt(neg.sum()))
    th = d['theta_est'][m]
    print(f"{f.split('/')[-1]:16s} id+ {idd[pos].mean():+5.2f} A ({pos.sum():3d})  id- {idd[neg].mean():+5.2f} A ({neg.sum():3d})  "
          f"hfi_d+ {hp:.4f}  hfi_d- {hn:.4f}  contrast {(hp-hn)/(0.5*(hp+hn))*100:+5.1f} % (+-{se/(0.5*(hp+hn))*100:.1f})  "
          f"theta {th[0]:+.2f}->{th[-1]:+.2f}")
