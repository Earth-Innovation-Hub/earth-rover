#!/usr/bin/env python3
"""Compare an ORB-SLAM3 EuRoC trajectory with a reference track (local ENU).

The reference is the drive's GPS (ref/gps.csv) or, for the twin, ground truth (t_ns,x,y,z,...)."""
import sys, csv, numpy as np

def load_traj(p):
    a = np.loadtxt(p)
    t = a[:, 0]
    t = t * 1e-9 if t[0] > 1e12 else t
    return t, a[:, 1:4]

def load_gps(p):
    rows = list(csv.DictReader(open(p)))
    if 'x' in rows[0]:
        t = np.array([int(r['t_ns']) for r in rows]) * 1e-9
        xyz = np.array([[float(r['x']), float(r['y']), float(r['z'])] for r in rows])
        return t, xyz - xyz[0]
    rows = [r for r in rows if int(r['status']) >= 0]
    t = np.array([int(r['t_ns']) for r in rows]) * 1e-9
    lat = np.radians([float(r['lat']) for r in rows]); lon = np.radians([float(r['lon']) for r in rows])
    alt = np.array([float(r['alt']) for r in rows])
    R = 6378137.0
    e = (lon - lon[0]) * R * np.cos(lat[0]); n = (lat - lat[0]) * R
    return t, np.c_[e, n, alt - alt[0]]

def umeyama(src, dst, scale):
    ms, md = src.mean(0), dst.mean(0)
    xs, xd = src - ms, dst - md
    U, S, Vt = np.linalg.svd(xd.T @ xs / len(src))
    D = np.eye(3); D[2, 2] = np.sign(np.linalg.det(U @ Vt))
    Rm = U @ D @ Vt
    s = (S * np.diag(D)).sum() / xs.var(0).sum() if scale else 1.0
    return s, Rm, md - s * Rm @ ms

traj, gpsf, start_ns = sys.argv[1], sys.argv[2], (int(sys.argv[3]) if len(sys.argv) > 3 else None)
tt, pt = load_traj(traj)
tg, pg = load_gps(gpsf)
seg = np.diff(pg[:, :2], axis=0); gps_len = np.linalg.norm(seg, axis=1).sum()
print(f"reference: {len(tg)} samples over {tg[-1]-tg[0]:.0f}s, horizontal path {gps_len:.0f} m")
keep = (tg >= tt[0]) & (tg <= tt[-1])
tg2, pg2 = tg[keep], pg[keep]
ps = np.c_[[np.interp(tg2, tt, pt[:, i]) for i in range(3)]].T
gap = np.array([np.min(np.abs(tt - x)) for x in tg2]); ok = gap < 0.2
ps, pg2 = ps[ok], pg2[ok]
print(f"slam: {len(tt)} poses, {tt[-1]-tt[0]:.0f}s span; {ok.sum()} reference samples matched")
if start_ns:
    total = (tg[-1] - tg[0])
    print(f"tracked span covers {100*(tt[-1]-tt[0])/total:.0f}% of the drive")
for scale in (True, False):
    s, Rm, tr = umeyama(ps[:, :2], pg2[:, :2], scale) if False else umeyama(np.c_[ps[:, :3]], np.c_[pg2[:, :2], np.zeros(len(pg2))], scale)
    al = (s * (Rm @ ps.T)).T + tr
    err = np.linalg.norm(al[:, :2] - pg2[:, :2], axis=1)
    slam_len = np.linalg.norm(np.diff(ps, axis=0), axis=1).sum()
    print(f"{'sim3' if scale else 'se3 '}: scale {s:.3f}  horizontal ATE rmse {np.sqrt((err**2).mean()):.2f} m  median {np.median(err):.2f}  max {err.max():.2f}  slam path {slam_len:.0f} (raw units)")