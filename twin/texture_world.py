#!/usr/bin/env python3
"""Give a create-twin world SDF textured ground tiles around home and textured building facades.

usage: texture_world.py WORLD.sdf TEXTURE_DIR_IN_CONTAINER

Visual only: collisions, poses and physics are untouched. Writes the file in place (same inode)
so the container's single-file bind mount sees it."""
import re, sys, random

path, tex = sys.argv[1], sys.argv[2]
s = open(path).read()
if 'twin-texture' in s:
    sys.exit('already textured')


def pbr(img, ambient='0.7 0.7 0.7 1'):
    return (f'<material><ambient>{ambient}</ambient><diffuse>1 1 1 1</diffuse>'
            f'<specular>0.05 0.05 0.05 1</specular>'
            f'<pbr><metal><albedo_map>{tex}/{img}</albedo_map><roughness>0.9</roughness>'
            f'<metalness>0</metalness></metal></pbr></material>')


rnd = random.Random(7)
tiles = []
T = 10.0
for ix, x in enumerate(range(-20, 30, 10)):        # east  -20..+30 m
    for iy, y in enumerate(range(-30, 20, 10)):    # north -30..+20 m
        img = f'ground_{rnd.randrange(4)}.png'
        yaw = rnd.choice([0, 1.5708, 3.1416, 4.7124])
        tiles.append(
            f'        <visual name="tile_{ix}_{iy}"><!-- twin-texture -->\n'
            f'          <pose>{x + T / 2} {y + T / 2} 0.004 0 0 {yaw}</pose>\n'
            f'          <cast_shadows>false</cast_shadows>\n'
            f'          <geometry><plane><normal>0 0 1</normal><size>{T} {T}</size></plane></geometry>\n'
            f'          {pbr(img)}\n'
            f'        </visual>\n')
anchor = '        <pose>0 0 0 0 -0 0</pose>\n        <inertial>'
assert s.count(anchor) == 1, 'ground_plane anchor not found'
s = s.replace(anchor, ''.join(tiles) + anchor)

old = '<material><ambient>0.55 0.55 0.5 1</ambient><diffuse>0.55 0.55 0.5 1</diffuse></material>'
n = s.count(old)
parts = s.split(old)
s = parts[0] + ''.join(pbr(f'facade_{i % 4}.png') + p for i, p in enumerate(parts[1:]))
with open(path, 'r+') as f:
    f.seek(0); f.write(s); f.truncate()
print(f'{len(tiles)} ground tiles, {n} facades')
