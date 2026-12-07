"""ROS 2 scene representations of the rover map, and their files on disk.

Global map   nav_msgs/OccupancyGrid (the log-odds grid), sensor_msgs/PointCloud2 (keyframe scans
             placed with the optimised poses, voxelised), nav_msgs/Path (optimised keyframes)
Local map    nav_msgs/OccupancyGrid, a rolling window round the rover with obstacles inflated in the
             Nav2 costmap convention (100 lethal, 99 inscribed, decaying to 1)
Semantics    visualization_msgs/MarkerArray: prior buildings by state (confirmed / missing / shifted /
             uncertain / unobserved), new objects by category with labels, frontiers
On disk      map_server pair (global.pgm + global.yaml, local.pgm + local.yaml), map_cloud.ply,
             trajectory.csv, scene_graph.json (map, buildings, objects, frontiers and their relations)"""
import json, math, os
from array import array

import numpy as np
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from scipy import ndimage
from sensor_msgs_py import point_cloud2
from std_msgs.msg import ColorRGBA, Header
from visualization_msgs.msg import Marker, MarkerArray

OCC, FREE = 0.85, -0.85
STATE_RGBA = {'confirmed': (0.2, 0.75, 0.3, 0.35), 'missing': (0.9, 0.15, 0.15, 0.25), 'shifted': (1.0, 0.55, 0.0, 0.5),
              'uncertain': (0.95, 0.85, 0.2, 0.3), 'unobserved': (0.6, 0.6, 0.6, 0.15)}
CAT_RGBA = {'car': (0.2, 0.5, 1.0, 0.9), 'tree': (0.1, 0.6, 0.1, 0.9), 'container': (0.7, 0.3, 0.9, 0.9),
            'barrier': (1.0, 0.4, 0.7, 0.9), 'unknown': (0.9, 0.9, 0.9, 0.9)}
PRIOR_RGBA = {'tree': (0.1, 0.45, 0.1, 0.3), 'vegetation_other': (0.3, 0.6, 0.2, 0.3), 'vehicle': (0.2, 0.4, 0.8, 0.3),
              'solar_panel': (0.1, 0.2, 0.5, 0.3)}


def is_building(b):
    return b.get('category') in ('building', 'house')


def occupancy_values(L):
    occ, free = L > OCC, L < FREE
    known = occ | free
    data = np.full(L.shape, -1, np.int8)
    data[known] = np.clip(100 / (1 + np.exp(-L[known])), 0, 100).astype(np.int8)
    return data


def grid_msg(values, res, ox, oy, stamp, frame='map'):
    g = OccupancyGrid()
    g.header.stamp, g.header.frame_id = stamp, frame
    g.info.resolution, g.info.height, g.info.width = float(res), values.shape[0], values.shape[1]
    g.info.origin.position.x, g.info.origin.position.y = float(ox), float(oy)
    g.info.origin.orientation.w = 1.0
    # an array('b') goes into the message as it is; a list is checked element by element (tens of ms a map)
    g.data = array('b', np.ascontiguousarray(values, np.int8).tobytes())
    return g


def local_costmap(L, res, o, here, half=15.0, inflate=1.0, decay=1.5):
    """Window of +-half m round here; returns (cost values, origin x, origin y)."""
    n = L.shape[0]
    o = np.broadcast_to(np.asarray(o, float), (2,))
    c = np.floor((np.asarray(here) - o) / res).astype(int)
    k = int(round(half / res))
    x0, y0 = c - k
    win = np.full((2 * k, 2 * k), np.nan, np.float32)
    xs, ys = max(x0, 0), max(y0, 0)
    xe, ye = min(x0 + 2 * k, n), min(y0 + 2 * k, n)
    if xe > xs and ye > ys:
        win[ys - y0:ye - y0, xs - x0:xe - x0] = L[ys:ye, xs:xe]
    known = ~np.isnan(win) & ((win > OCC) | (win < FREE))
    occ = known & (win > OCC)
    cost = np.where(known, 0, -1).astype(np.int16)
    if occ.any():
        d = ndimage.distance_transform_edt(~occ) * res
        infl = np.where(d <= inflate, 99, np.clip(np.round(98 * np.exp(-(d - inflate) / decay)), 0, 98)).astype(np.int16)
        cost = np.where(infl > 0, np.maximum(cost, infl), cost)
        cost[occ] = 100
    return cost.astype(np.int8), o[0] + x0 * res, o[1] + y0 * res


def path_msg(poses, stamp, frame='map'):
    p = Path()
    p.header.stamp, p.header.frame_id = stamp, frame
    for x, y, th in poses:
        m = PoseStamped()
        m.header = p.header
        m.pose.position.x, m.pose.position.y = float(x), float(y)
        m.pose.orientation.z, m.pose.orientation.w = math.sin(th / 2), math.cos(th / 2)
        p.poses.append(m)
    return p


def world_cloud(kfs, poses, voxel=0.25):
    out = []
    for kf, (x, y, th) in zip(kfs, poses):
        b = kf['pts']
        b = b[(b[:, 2] > 0.15) & (b[:, 2] < 8.0)]
        c, s = math.cos(th), math.sin(th)
        out.append(np.c_[b[:, 0] * c - b[:, 1] * s + x, b[:, 0] * s + b[:, 1] * c + y, b[:, 2]])
    if not out:
        return np.zeros((0, 3), np.float32)
    p = np.vstack(out)
    _, idx = np.unique(np.floor(p / voxel).astype(np.int64), axis=0, return_index=True)
    return p[idx].astype(np.float32)


def cloud_msg(pts, stamp, frame='map'):
    return point_cloud2.create_cloud_xyz32(Header(stamp=stamp, frame_id=frame), pts.tolist())


def _rgba(t):
    return ColorRGBA(r=float(t[0]), g=float(t[1]), b=float(t[2]), a=float(t[3]))


def _box(mid, ns, x, y, z, yaw, sx, sy, sz, rgba, stamp, frame):
    m = Marker()
    m.header.stamp, m.header.frame_id = stamp, frame
    m.ns, m.id, m.type, m.action = ns, mid, Marker.CUBE, Marker.ADD
    m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), float(z)
    m.pose.orientation.z, m.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    m.scale.x, m.scale.y, m.scale.z = max(float(sx), 0.05), max(float(sy), 0.05), max(float(sz), 0.05)
    m.color = _rgba(rgba)
    return m


def _text(mid, ns, x, y, z, text, stamp, frame, size=1.2):
    m = Marker()
    m.header.stamp, m.header.frame_id = stamp, frame
    m.ns, m.id, m.type, m.action = ns, mid, Marker.TEXT_VIEW_FACING, Marker.ADD
    m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), float(z)
    m.pose.orientation.w = 1.0
    m.scale.z, m.text = size, text
    m.color = _rgba((1, 1, 1, 0.95))
    return m


def markers(prior, bstate, objects, frontiers, stamp, frame='map'):
    arr = MarkerArray()
    clear = Marker()
    clear.header.frame_id, clear.action = frame, Marker.DELETEALL
    arr.markers.append(clear)
    i = 0
    for b in prior:
        if not is_building(b):
            h = max(float(b['size'][2]), 0.3)
            arr.markers.append(_box(i, 'prior_objects', b['c'][0], b['c'][1], h / 2, b['yaw'], b['s'][0], b['s'][1], h,
                                    PRIOR_RGBA.get(b.get('category'), (0.6, 0.6, 0.6, 0.3)), stamp, frame)); i += 1
            continue
        st = bstate.get(b['id'], {}).get('state', 'unobserved')
        h = float(b.get('size', [0, 0, 8.0])[2] or 8.0)
        arr.markers.append(_box(i, 'buildings', b['c'][0], b['c'][1], h / 2, b['yaw'], b['s'][0], b['s'][1], h,
                                STATE_RGBA[st] if st != 'shifted' else (0.6, 0.6, 0.6, 0.15), stamp, frame)); i += 1
        if st == 'shifted':
            sb = bstate[b['id']]
            arr.markers.append(_box(i, 'buildings', b['c'][0] + sb['shift_e'], b['c'][1] + sb['shift_n'], h / 2, b['yaw'],
                                    b['s'][0], b['s'][1], h, STATE_RGBA['shifted'], stamp, frame)); i += 1
        if st in ('missing', 'shifted'):
            arr.markers.append(_text(i, 'building_labels', b['c'][0], b['c'][1], h + 1.5, f"{b['id']} {st}", stamp, frame)); i += 1
    for o in objects:
        h = max(o['height'], 0.3)
        arr.markers.append(_box(i, 'objects', o['center'][0], o['center'][1], h / 2, o['yaw'], o['length'], max(o['width'], 0.3), h,
                                CAT_RGBA.get(o['category'], CAT_RGBA['unknown']), stamp, frame)); i += 1
        arr.markers.append(_text(i, 'object_labels', o['center'][0], o['center'][1], h + 0.8,
                                 f"{o['category']} {o['p_exists']:.2f}", stamp, frame, 0.8)); i += 1
    if frontiers:
        m = Marker()
        m.header.stamp, m.header.frame_id = stamp, frame
        m.ns, m.id, m.type, m.action = 'frontiers', i, Marker.SPHERE_LIST, Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.8
        m.color = _rgba((1.0, 0.9, 0.1, 0.9))
        m.points = [Point(x=float(f['center'][0]), y=float(f['center'][1]), z=0.4) for f in frontiers]
        arr.markers.append(m)
    return arr


def scene_graph(prior, bstate, objects, frontiers, poses, known_m2):
    """Map-level scene graph: buildings and objects as nodes, spatial relations as edges."""
    nodes = [{'id': 'map', 'type': 'map', 'frame': 'map (ENU m)', 'known_m2': known_m2}]
    edges = []
    blds = []
    for b in prior:
        if not is_building(b):
            nodes.append({'id': b['id'], 'type': 'object', 'category': b.get('category'), 'source': b.get('source', 'prior'),
                          'center': [round(float(v), 2) for v in b['c']], 'size': [round(float(v), 2) for v in b['size']],
                          'yaw': round(float(b['yaw']), 4)})
            edges.append({'from': 'map', 'to': b['id'], 'rel': 'contains'})
            continue
        st = dict(bstate.get(b['id'], {'state': 'unobserved'}))
        c = b['c'] + np.array([st.get('shift_e', 0.0), st.get('shift_n', 0.0)])
        if st['state'] != 'missing':
            blds.append(dict(b, c=c))
        nodes.append({'id': b['id'], 'type': 'building', 'category': b.get('category'), 'source': b.get('source', 'prior'), 'center': [round(float(v), 2) for v in c],
                      'size': [round(float(v), 2) for v in b['s']], 'yaw': round(float(b['yaw']), 4), **st})
        edges.append({'from': 'map', 'to': b['id'], 'rel': 'contains'})
    for o in objects:
        nodes.append({'type': 'object', 'source': 'lidar', **o})
        edges.append({'from': 'map', 'to': o['id'], 'rel': 'contains'})
        if blds:
            d, b = min((float(np.hypot(*(b['c'] - np.array(o['center'])))) - float(max(b['s'])) / 2, b) for b in blds)
            if d < 8.0:
                edges.append({'from': o['id'], 'to': b['id'], 'rel': 'near', 'gap_m': round(max(d, 0.0), 1)})
    for k, o in enumerate(objects):
        for q in objects[k + 1:]:
            d = math.dist(o['center'], q['center'])
            if d < 6.0:
                edges.append({'from': o['id'], 'to': q['id'], 'rel': 'near', 'gap_m': round(d, 1)})
    for j, f in enumerate(frontiers):
        nodes.append({'id': f'frontier_{j}', 'type': 'frontier', **f})
    return {'nodes': nodes, 'edges': edges, 'trajectory_keyframes': len(poses)}


def write_pgm_yaml(path_noext, values, res, ox, oy):
    """map_server format: occupied black, free white, unknown grey; row 0 of the image is the top (max y)."""
    img = np.full(values.shape, 205, np.uint8)
    img[(values >= 0) & (values <= 25)] = 254
    img[values >= 65] = 0
    img = np.flipud(img)
    with open(path_noext + '.pgm', 'wb') as f:
        f.write(f'P5\n{img.shape[1]} {img.shape[0]}\n255\n'.encode())
        f.write(img.tobytes())
    with open(path_noext + '.yaml', 'w') as f:
        f.write(f'image: {os.path.basename(path_noext)}.pgm\nmode: trinary\nresolution: {res}\n'
                f'origin: [{ox}, {oy}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')


def write_ply(path, pts):
    with open(path, 'wb') as f:
        f.write(f'ply\nformat binary_little_endian 1.0\nelement vertex {len(pts)}\n'
                'property float x\nproperty float y\nproperty float z\nend_header\n'.encode())
        f.write(np.asarray(pts, '<f4').tobytes())


def save_all(d, L, res, o, here, kfs, poses, prior, bstate, objects, frontiers, known_m2):
    os.makedirs(d, exist_ok=True)
    ox, oy = np.broadcast_to(np.asarray(o, float), (2,))
    write_pgm_yaml(os.path.join(d, 'global'), occupancy_values(L), res, ox, oy)
    lc, lx, ly = local_costmap(L, res, o, here)
    write_pgm_yaml(os.path.join(d, 'local'), lc, res, float(lx), float(ly))
    pts = world_cloud(kfs, poses)
    write_ply(os.path.join(d, 'map_cloud.ply'), pts)
    with open(os.path.join(d, 'trajectory.csv'), 'w') as f:
        f.write('t,x,y,yaw\n')
        for kf, (x, y, th) in zip(kfs, poses):
            f.write(f"{kf['stamp']:.3f},{x:.3f},{y:.3f},{th:.4f}\n")
    with open(os.path.join(d, 'scene_graph.json'), 'w') as f:
        json.dump(scene_graph(prior, bstate, objects, frontiers, poses, known_m2), f, indent=1)
    # every keyframe's levelled body points with its optimised pose: enough to rebuild the map offline
    if kfs:
        np.savez_compressed(os.path.join(d, 'keyframes.npz'),
                            pts=np.vstack([kf['pts'] for kf in kfs]).astype(np.float32),
                            offsets=np.cumsum([0] + [len(kf['pts']) for kf in kfs]),
                            stamps=np.array([kf['stamp'] for kf in kfs]), zb=np.array([kf['zb'] for kf in kfs]),
                            poses=np.array(poses, float))
    return {'dir': d, 'cloud_points': int(len(pts)), 'keyframes': len(poses)}
