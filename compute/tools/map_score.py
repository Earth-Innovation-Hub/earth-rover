"""Score the live map (map/objects doc + slam/pose CSV) against the twin's hidden truth.

usage: map_score.py MAP_DOC.json SLAM.csv GT.csv WORLD_TRUTH.json
"""
import json, math, sys
import numpy as np

doc = json.load(open(sys.argv[1]))
slam = np.genfromtxt(sys.argv[2], delimiter=',', names=True)
gt = np.genfromtxt(sys.argv[3], delimiter=',', names=True)
truth = json.load(open(sys.argv[4]))

# --- pose: slam (map ENU) vs gz truth at the same sim time
gyaw = np.arctan2(2 * (gt['qw'] * gt['qz'] + gt['qx'] * gt['qy']), 1 - 2 * (gt['qy'] ** 2 + gt['qz'] ** 2))
ok = (slam['t_ns'] >= gt['t_ns'][0]) & (slam['t_ns'] <= gt['t_ns'][-1])
s = slam[ok]
gx, gy = np.interp(s['t_ns'], gt['t_ns'], gt['x']), np.interp(s['t_ns'], gt['t_ns'], gt['y'])
gya = np.interp(s['t_ns'], gt['t_ns'], np.unwrap(gyaw))
dp = np.hypot(s['x'] - gx, s['y'] - gy)
dy = np.degrees((s['yaw'] - gya + np.pi) % (2 * np.pi) - np.pi)
path = float(np.hypot(np.diff(gt['x']), np.diff(gt['y'])).sum())
print(f'POSE  {len(s)} poses over {path:.0f} m driven: position RMSE {np.sqrt((dp**2).mean()):.2f} m, '
      f'max {dp.max():.2f} m, final {dp[-1]:.2f} m; heading mean {dy.mean():+.1f} deg, |max| {np.abs(dy).max():.1f} deg')

# --- prior changes
B = doc['buildings']
objs = {o['id']: o for o in truth['objects']}
for bid in truth.get('removed', []):
    print(f'REMOVED {bid}: mapper says {B.get(bid, {"state": "not in view"})}')
states = {}
for bid, st in B.items():
    states[st['state']] = states.get(st['state'], 0) + 1
print('BUILDING STATES', states)
for bid, st in sorted(B.items()):
    if st['state'] in ('shifted', 'missing'):
        print(f'  {bid}: {st}')

# --- unknown objects: is each planted object found, with what category?
path_xy = np.c_[gt['x'], gt['y']][::25]
mo = doc['objects']
mc = np.array([o['center'] for o in mo]) if mo else np.zeros((0, 2))
used = set()
print('UNKNOWNS (within 25 m of the driven path)')
for o in truth['objects']:
    if o['category'] == 'building' or not o['id'].startswith('unk_'):
        continue
    c = np.array(o['center'][:2])
    near_path = np.hypot(*(path_xy - c).T).min()
    if len(mc):
        d = np.hypot(*(mc - c).T)
        j = int(d.argmin())
    if near_path > 25:
        print(f'  {o["id"]:16s} {o["category"]:10s} out of range ({near_path:.0f} m from path)')
        continue
    if len(mc) and d[j] < 2.5:
        used.add(j)
        m = mo[j]
        print(f'  {o["id"]:16s} {o["category"]:10s} FOUND as {m["category"]:9s} {m["id"]:8s} off {d[j]:.2f} m '
              f'size {m["length"]:.1f}x{m["width"]:.1f}x{m["height"]:.1f} (truth {o["size"][0]:.1f}x{o["size"][1]:.1f}x{o["size"][2]:.1f}) p {m["p_exists"]}')
    else:
        print(f'  {o["id"]:16s} {o["category"]:10s} MISSED (nearest map object {d[j] if len(mc) else float("nan"):.1f} m, path {near_path:.0f} m)')

# --- the rest of the map's objects: explained by other truth geometry, or false
print(f'OTHER MAP OBJECTS ({len(mo) - len(used)})')
tc = [(o['id'], np.array(o['center'][:2]), max(o['size'][:2]) / 2) for o in truth['objects']]
for j, m in enumerate(mo):
    if j in used:
        continue
    c = np.array(m['center'])
    best = min(tc, key=lambda t: np.hypot(*(t[1] - c)) - t[2])
    gap = np.hypot(*(best[1] - c)) - best[2]
    print(f'  {m["id"]:8s} {m["category"]:9s} at ({c[0]:6.1f},{c[1]:6.1f}) {m["length"]:.1f}x{m["width"]:.1f}x{m["height"]:.1f} '
          f'p {m["p_exists"]:.2f}  nearest truth {best[0]} edge gap {gap:.1f} m')
print('FRONTIERS', len(doc['frontiers']), ' KNOWN m2', doc['known_m2'], ' FACTORS', doc['factors'], ' ALIGN', doc['align'])
