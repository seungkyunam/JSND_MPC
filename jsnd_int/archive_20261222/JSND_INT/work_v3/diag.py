"""diag.py <ctrl_dir> [k=v ...]: one lap of lap_sim with failure trace (offline)."""
import sys, collections
sys.path.insert(0, sys.argv[1]); sys.path.insert(1, '/home/jsnd/JSND_INT/work_v3')
import numpy as np, yaml, lap_sim
ov = dict(mpc_speed_source='integrated'); ov.update({k: yaml.safe_load(v) for k, v in (a.split('=') for a in sys.argv[2:])})
c, p = lap_sim.build('mpc', '5p0', ov, 50)
m = c.lateral_mpc; orig = m.solve; n = [0]; shown = collections.Counter()
def solve(*a, **k):
    r = orig(*a, **k); n[0] += 1
    if not r.success and shown[r.status] < 6:
        shown[r.status] += 1
        print(n[0], r.status, 'v=%.2f prev_steer=%.3f cont=%d' % (a[0][3], a[2], m.continuation))
    return r
m.solve = solve
lap_sim.build = lambda *a, **k: (c, p)
res, R = lap_sim.simulate('mpc', '5p0', {}, 50, 1, t_max=15)
