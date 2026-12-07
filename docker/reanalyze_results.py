#!/usr/bin/env python
"""Re-compute Table I (RMSE / median abs. error of horizontal velocity, m/s) from the
authors' bundled flight outputs in script/results (cf_vel*, px_vxvy*, vicon_vxvy*).
The raw bags are not public; these text files are the recorded estimator outputs.
Conventions found in the data: vy of CF and PX4Flow has the opposite sign of the Vicon vy
(body vs. world frame); estimates lag Vicon by ~0.1-0.17 s; compare.py scales CF by 0.75."""
from __future__ import print_function
import sys
import numpy as np

d = sys.argv[1] if len(sys.argv) > 1 else 'script/results'
PAPER = {1: (0.069, 0.054, 0.145, 0.117), 2: (0.072, 0.058, 0.167, 0.138),
         3: (0.074, 0.057, 0.148, 0.123), 4: (0.069, 0.053, 0.140, 0.110)}


def metrics(e, v, scale, lag):
    t = e[:, 0] + lag
    m = (t >= v[0, 0]) & (t <= v[-1, 0])
    gx = np.interp(t[m], v[:, 0], v[:, 1])
    gy = np.interp(t[m], v[:, 0], v[:, 2])
    err = np.concatenate([scale * e[m, 1] - gx, -scale * e[m, 2] - gy])
    return np.sqrt(np.mean(err ** 2)), np.median(np.abs(err))


def best_lag(e, v, scale):
    lags = np.arange(-0.5, 0.5, 0.01)
    return lags[int(np.argmin([metrics(e, v, scale, l)[0] for l in lags]))]


rows = []
print('%-5s %-28s %-22s %-22s %-22s' % ('test', 'variant', 'CF RMSE / MedAE', 'PX4Flow RMSE / MedAE',
                                         'paper CF | PX4Flow'))
for k in range(1, 5):
    v = np.loadtxt('%s/vicon_vxvy%d.txt' % (d, k), comments='#')
    p = np.loadtxt('%s/px_vxvy%d.txt' % (d, k), comments='#')
    c = np.loadtxt('%s/cf_vel%d.txt' % (d, k), comments='#')
    for name, sc, align in (('raw (no lag, scale 1)', 1.0, False), ('lag-aligned, scale 1', 1.0, True),
                            ('lag-aligned, CF x0.75', 0.75, True)):
        lc = best_lag(c, v, sc) if align else 0.0
        lp = best_lag(p, v, 1.0) if align else 0.0
        cr, cm = metrics(c, v, sc, lc)
        pr, pm = metrics(p, v, 1.0, lp)
        rows.append((name, cr, cm, pr, pm))
        print('%-5s %-28s %.3f / %.3f (lag %.2f)  %.3f / %.3f (lag %.2f)  %.3f/%.3f | %.3f/%.3f' %
              ((k, name, cr, cm, lc, pr, pm, lp) + PAPER[k]))
for name in ('raw (no lag, scale 1)', 'lag-aligned, scale 1', 'lag-aligned, CF x0.75'):
    a = np.array([r[1:] for r in rows if r[0] == name])
    print('MEAN  %-28s CF %.3f / %.3f   PX4Flow %.3f / %.3f   (paper tests 1-4: CF 0.071/0.056, PX4Flow 0.150/0.122)'
          % ((name,) + tuple(a.mean(0))))
