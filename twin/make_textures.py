#!/usr/bin/env python3
"""Procedural textures for the twin world: ground tiles (asphalt/gravel) and building facades.

Feature-rich but non-repeating so ORB-SLAM3 has corners to track and loop closure is not fooled."""
import os, sys, cv2, numpy as np

out = sys.argv[1] if len(sys.argv) > 1 else '/data/twin_textures'
os.makedirs(out, exist_ok=True)


def noise(rng, n, scales):
    acc = np.zeros((n, n), np.float32)
    for s, w in scales:
        k = max(1, n // s)
        acc += w * cv2.resize(rng.standard_normal((k, k)).astype(np.float32), (n, n), interpolation=cv2.INTER_CUBIC)
    return acc


def ground(seed, n=2048):
    rng = np.random.default_rng(seed)
    base = 0.45 + 0.06 * rng.standard_normal()
    g = base + noise(rng, n, [(4, 0.04), (32, 0.05), (256, 0.06), (1024, 0.05)])
    g += 0.05 * rng.standard_normal((n, n)).astype(np.float32)  # grain at ~5 mm
    # stones, cracks, oil stains, painted marks
    for _ in range(rng.integers(1500, 3000)):
        c = tuple(int(v) for v in rng.integers(0, n, 2))
        ax = (int(rng.integers(2, 12)), int(rng.integers(2, 10)))
        cv2.ellipse(g, c, ax, float(rng.uniform(0, 180)), 0, 360, float(rng.uniform(0.15, 0.85)), -1)
    for _ in range(rng.integers(15, 40)):
        p = rng.integers(0, n, 2).astype(np.float64)
        pts = [p.copy()]
        for _ in range(rng.integers(5, 30)):
            p += rng.normal(0, 25, 2); pts.append(p.copy())
        cv2.polylines(g, [np.array(pts, np.int32)], False, float(rng.uniform(0.1, 0.25)), int(rng.integers(1, 4)))
    for _ in range(rng.integers(5, 15)):
        c = tuple(int(v) for v in rng.integers(0, n, 2))
        cv2.circle(g, c, int(rng.integers(20, 120)), float(base - rng.uniform(0.08, 0.18)), -1)
    for _ in range(rng.integers(2, 6)):
        x, y = (int(v) for v in rng.integers(0, n - 300, 2))
        w, h = int(rng.integers(20, 60)), int(rng.integers(150, 400))
        cv2.rectangle(g, (x, y), (x + w, y + h), float(rng.uniform(0.8, 0.95)), -1)
    g = cv2.GaussianBlur(g, (0, 0), 0.8)
    return np.clip(g * 255, 0, 255).astype(np.uint8)


def facade(seed, w=2048, h=1024):
    rng = np.random.default_rng(seed)
    base = rng.uniform(0.45, 0.75)
    f = base + cv2.resize(noise(rng, w, [(16, 0.03), (128, 0.04), (512, 0.05)]), (w, h))
    f += 0.03 * rng.standard_normal((h, w)).astype(np.float32)
    floors, cols = int(rng.integers(2, 4)), int(rng.integers(8, 20))
    fh, cw = h / floors, w / cols
    for i in range(floors):
        for j in range(cols):
            if rng.random() < 0.15:
                continue
            x0 = int(j * cw + cw * rng.uniform(0.15, 0.3)); x1 = int((j + 1) * cw - cw * rng.uniform(0.15, 0.3))
            y0 = int(i * fh + fh * rng.uniform(0.2, 0.3)); y1 = int((i + 1) * fh - fh * rng.uniform(0.15, 0.3))
            cv2.rectangle(f, (x0, y0), (x1, y1), float(rng.uniform(0.05, 0.4)), -1)
            cv2.rectangle(f, (x0, y0), (x1, y1), float(rng.uniform(0.8, 0.95)), 3)
            if rng.random() < 0.5:
                xm = (x0 + x1) // 2; cv2.line(f, (xm, y0), (xm, y1), 0.85, 3)
    for _ in range(rng.integers(5, 25)):  # stains, signs, pipes
        x = int(rng.integers(0, w)); cv2.line(f, (x, int(rng.integers(0, h // 2))), (x, h), float(rng.uniform(0.2, 0.5)), int(rng.integers(2, 8)))
    for _ in range(rng.integers(1, 4)):
        x, y = int(rng.integers(0, w - 300)), int(rng.integers(0, h - 120))
        cv2.rectangle(f, (x, y), (x + int(rng.integers(120, 300)), y + int(rng.integers(40, 120))), float(rng.uniform(0.0, 1.0)), -1)
    f = cv2.GaussianBlur(f, (0, 0), 0.7)
    return np.clip(f * 255, 0, 255).astype(np.uint8)


for i in range(4):
    cv2.imwrite(f'{out}/ground_{i}.png', ground(100 + i))
for i in range(4):
    cv2.imwrite(f'{out}/facade_{i}.png', facade(200 + i))
for p in sorted(os.listdir(out)):
    a = cv2.imread(f'{out}/{p}', 0)
    kp = cv2.ORB_create(1500).detect(cv2.resize(a, (1024, 1024 * a.shape[0] // a.shape[1])), None)
    print(p, a.shape, 'orb keypoints', len(kp))
