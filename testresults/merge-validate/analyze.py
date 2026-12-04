import csv, sys, glob, os, statistics as st
O = 'testresults/merge-validate'
def load(n):
    r = list(csv.DictReader(open(f'{O}/{n}.csv')))
    return [{k: float(v) for k, v in x.items()} for x in r]
def win(r, a, b):
    T = r[-1]['t']; return [x for x in r if a*T <= x['t'] <= b*T]
def pk(r): return max(max(abs(x['i_a']), abs(x['i_b']), abs(x['i_c'])) for x in r)
def row(n, segs):
    r = load(n); states = sorted({int(x['state']) for x in r})
    out = [f'{n:15s} states={states} peak={pk(win(r,0.1,0.98)):.2f}A']
    for lab, a, b in segs:
        w = win(r, a, b)
        oh = [x['omega_hall'] for x in w]; om = [x['omega_m']*7 for x in w]
        out.append(f'{lab}: ω_hall {st.mean(oh):7.1f}±{st.pstdev(oh):5.1f} min {min(oh):7.1f} | ω_m·pp {st.mean(om):7.1f} | iq {st.mean(x["i_q"] for x in w):5.2f} pk {pk(w):.2f}')
    print('  '.join(out[:1])); [print('     ', s) for s in out[1:]]
for n in ['hallfoc_w200','hallfoc_w300','hallfoc_w500','hallfoc_w-300']:
    row(n, [('steady', 0.5, 0.95)])
row('hallpos_720', [('move', 0.12, 0.5), ('end', 0.8, 0.95)])
row('six_catch_300', [('foc', 0.4, 0.58), ('handover', 0.6, 0.75), ('six', 0.8, 0.95)])
for n in ['six_rev_120', 'six_rev_180']:
    row(n, [('fwd', 0.4, 0.58), ('reversing', 0.6, 0.75), ('rev', 0.85, 0.95)])
for n in ['if_fly_neg', 'if_fly_pos']:
    row(n, [('foc', 0.4, 0.58), ('entry', 0.6, 0.7), ('if', 0.8, 0.95)])
row('sl_tiny_iqlim', [('run', 0.2, 0.95)])
row('sl_w400', [('steady', 0.5, 0.95)])
