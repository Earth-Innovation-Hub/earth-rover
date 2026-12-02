#!/usr/bin/env python3
"""Left (wide) camera of an exported drive -> masked EuRoC copy (rider's head blacked out)."""
import os, sys, cv2, numpy as np
src, dst = sys.argv[1], sys.argv[2]
os.makedirs(f'{dst}/mav0/cam0/data', exist_ok=True)
if not os.path.exists(f'{dst}/mav0/imu0'):
    os.symlink(f'{src}/mav0/imu0', f'{dst}/mav0/imu0')
mask = np.full((768, 1024), 255, np.uint8)
cv2.ellipse(mask, (410, 768), (260, 300), 0, 180, 360, 0, -1)
names = sorted(os.listdir(f'{src}/mav0/cam0/data'))
for i, n in enumerate(names):
    g = cv2.imread(f'{src}/mav0/cam0/data/{n}', 0)
    cv2.imwrite(f'{dst}/mav0/cam0/data/{n}', cv2.bitwise_and(g, mask))
    if i == len(names) // 2:
        cv2.imwrite(f'{dst}/mask_example.jpg', cv2.bitwise_and(g, mask))
with open(f'{dst}/cam0_times.txt', 'w') as f:
    f.writelines(n[:-4] + '\n' for n in names)
print('masked', len(names))