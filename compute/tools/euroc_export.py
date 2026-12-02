#!/usr/bin/env python3
"""Export an earth-rover drive (MCAP or sqlite3 bag) to EuRoC layout for the ORB-SLAM3 examples.

usage: euroc_export.py BAG OUT [TOPIC_PREFIX]   (prefix = the twin's callsign namespace)"""
import os, sys, csv, cv2, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image, Imu, NavSatFix
from nav_msgs.msg import Odometry

bag, out = sys.argv[1], sys.argv[2]
pre = sys.argv[3].rstrip('/') if len(sys.argv) > 3 else ''
W, H = 1024, 768
cams = {f'{pre}/stereo/left/image_raw': 'cam0', f'{pre}/stereo/right/image_raw': 'cam1'}
IMU, FIX, ODOM = f'{pre}/mavros/imu/data_raw', f'{pre}/mavros/global_position/raw/fix', f'{pre}/mavros/local_position/odom'
types = {IMU: Imu, FIX: NavSatFix, ODOM: Odometry, **{k: Image for k in cams}}
for c in cams.values():
    os.makedirs(f'{out}/mav0/{c}/data', exist_ok=True)
os.makedirs(f'{out}/mav0/imu0', exist_ok=True)
os.makedirs(f'{out}/ref', exist_ok=True)
camcsv = {c: open(f'{out}/mav0/{c}/data.csv', 'w') for c in cams.values()}
for f in camcsv.values():
    f.write('#timestamp [ns],filename\n')
imu = open(f'{out}/mav0/imu0/data.csv', 'w')
imu.write('#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n')
gps = csv.writer(open(f'{out}/ref/gps.csv', 'w')); gps.writerow(['t_ns', 'lat', 'lon', 'alt', 'status', 'cov_e', 'cov_n', 'cov_u'])
odo = csv.writer(open(f'{out}/ref/px4_odom.csv', 'w')); odo.writerow(['t_ns', 'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw', 'vx', 'vy', 'vz'])

r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=bag, storage_id=''), rosbag2_py.ConverterOptions('', ''))
present = {t.name for t in r.get_all_topics_and_types()}
types = {k: v for k, v in types.items() if k in present}
r.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
bayer = {'bayer_gbrg8': cv2.COLOR_BayerGR2GRAY, 'bayer_rggb8': cv2.COLOR_BayerBG2GRAY,
         'bayer_grbg8': cv2.COLOR_BayerGB2GRAY, 'bayer_bggr8': cv2.COLOR_BayerRG2GRAY}
n = {k: 0 for k in types}
while r.has_next():
    topic, data, _ = r.read_next()
    m = deserialize_message(data, types[topic])
    t = m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec
    n[topic] += 1
    if topic in cams:
        c = cams[topic]
        a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width]
        g = cv2.cvtColor(a, bayer[m.encoding]) if m.encoding in bayer else a
        g = cv2.resize(g, (W, H), interpolation=cv2.INTER_AREA)
        cv2.imwrite(f'{out}/mav0/{c}/data/{t}.png', g)
        camcsv[c].write(f'{t},{t}.png\n')
    elif topic == IMU:
        w, a = m.angular_velocity, m.linear_acceleration
        imu.write(f'{t},{w.x:.9f},{w.y:.9f},{w.z:.9f},{a.x:.9f},{a.y:.9f},{a.z:.9f}\n')
    elif topic == FIX:
        c = m.position_covariance
        gps.writerow([t, f'{m.latitude:.9f}', f'{m.longitude:.9f}', f'{m.altitude:.3f}', m.status.status, c[0], c[4], c[8]])
    else:
        p, q, v = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist.linear
        odo.writerow([t, p.x, p.y, p.z, q.x, q.y, q.z, q.w, v.x, v.y, v.z])
    if sum(n.values()) % 5000 == 0:
        print(n, flush=True)
for c in cams.values():
    os.system(f"tail -n +2 {out}/mav0/{c}/data.csv | cut -d, -f1 > {out}/{c}_times.txt")
print('done', n, flush=True)