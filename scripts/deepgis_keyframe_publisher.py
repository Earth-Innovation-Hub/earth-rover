#!/usr/bin/env python3
"""
DeepGIS Keyframe Publisher

Posts georeferenced camera keyframes to DeepGIS (/label/api/vehicles/frame/), so following
the rover on the globe shows what it sees, and the AI pilot can describe it. A keyframe is
sent when the rover has driven distance_m, turned turn_deg, or heartbeat_sec has passed,
never more often than min_interval_sec and never above max_kbps on average.

The camera is not subscribed between keyframes: for each one a subscription is created, one
raw frame taken and the subscription destroyed, so the 15 Hz stream is not copied all the
time. The raw topic is used because the compressed one JPEG-encodes the Bayer mosaic as
grayscale, which loses the colour.

With spectrometer_topic set, each keyframe is followed by a spectral product
(/label/api/vehicles/product/): the spectrometer reading integrated across the moment the
frame was taken, reduced by spectral_product.py, with the laser range to the target. The
frame is held for up to SPECTRUM_WAIT_SEC for that reading; if none comes it goes alone.

DeepGIS may answer a spectral product with acquisition advice: what the spectrometer's
exposure control should aim for, given the sun, the rover's heading and the frame it just
received. That advice is passed on as JSON on policy_topic; the spectrometer driver clamps
it, uses it, and drops it when it is not renewed. Nothing else comes back from DeepGIS.

Each keyframe also carries fcu_pose: the Pixhawk EKF's ODOMETRY sample nearest the frame,
decoded from MAVROS's raw MAVLink stream (mavlink_topic) because MAVROS's own odometry
topic turns PX4's NaN off-diagonals into an all-NaN covariance. It is PX4's frame: local
NED position and velocity, body FRD quaternion [w, x, y, z] and rates, and the two
21-element upper-triangle covariances as sent (null where PX4 sent NaN), with the latest
ESTIMATOR_STATUS accuracies, the GPS fix's position variance and the camera mount parameters
(pitch, field of view, height above ground). It is the body pose, not the camera's: the
camera is mounted parallel to the controller, but the alignment is not calibrated.

Without a compass the heading sent is the course over ground from the last time the rover
moved. It is sent for COURSE_KEEP_SEC after that and then left out: a rover parked for
longer may have been turned.

Reference panel: with the instruments on a panel of known reflectance, set
reference_reflectance to it (ros2 param set <node> reference_reflectance 0.5). A keyframe is
taken at once and each spectral product is marked reference: {reflectance}, which DeepGIS
uses to turn the readings around it into reflectance. The parameter returns to 0 after
reference_hold_sec.

Same bearer key as the pose publisher (key_file, mode 600).
"""

import json
import math
import os
import queue
import struct
import threading
import time
from collections import deque

import cv2
import numpy as np
import requests
import rclpy
from geometry_msgs.msg import TwistStamped
from mavros_msgs.msg import Mavlink
from mavros_msgs.srv import MessageInterval
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image, NavSatFix
from std_msgs.msg import Float64, Float64MultiArray, String

import spectral_product

FRESH_SEC = 5.0
SPECTRUM_FRESH_SEC = 2.0   # the spectrometer counts as running if it reported this recently
SPECTRUM_WAIT_SEC = 1.5    # how long a frame waits for the reading that spans it
STATUS_FRESH_SEC = 1.0     # the driver's status belongs to a spectrum that follows it this closely
LASER_KEEP = 64            # laser samples kept (10 Hz: about 6 s)
HEADING_FRESH_SEC = 3.0
COURSE_MIN_SPEED = 0.5
COURSE_KEEP_SEC = 3600.0   # how long the last course over ground stands in for a heading
GRAB_TIMEOUT_SEC = 3.0
EARTH_R = 6371000.0

ODOMETRY_ID = 331
ESTIMATOR_STATUS_ID = 230
ODOMETRY = struct.Struct('<Q13f21f21fBBBBb')
ESTIMATOR_STATUS = struct.Struct('<Q8fH')
FCU_KEEP = 64              # ODOMETRY samples kept (20 Hz: about 3 s)
FCU_MATCH_SEC = 0.25       # an EKF sample further than this from the frame is not attached
ESTIMATOR_FRESH_SEC = 2.0
FCU_SILENT_SEC = 5.0       # no ODOMETRY this long: ask PX4 for the streams again
FCU_ASK_EVERY_SEC = 30.0
FCU_STREAMS = ((ODOMETRY_ID, 20.0), (ESTIMATOR_STATUS_ID, 5.0))
META_MAX = 3800            # DeepGIS refuses an X-Frame-Meta over 4096 bytes

BAYER = {
    'bayer_rggb8': cv2.COLOR_BayerBG2BGR,
    'bayer_bggr8': cv2.COLOR_BayerRG2BGR,
    'bayer_gbrg8': cv2.COLOR_BayerGR2BGR,
    'bayer_grbg8': cv2.COLOR_BayerGB2BGR,
}


def to_bgr(msg):
    """sensor_msgs/Image (8-bit) as a BGR array, or None for an unsupported encoding."""
    enc = msg.encoding.lower()
    channels = 3 if enc in ('rgb8', 'bgr8') else 1
    a = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.step)
    a = np.ascontiguousarray(a[:, :msg.width * channels]).reshape(msg.height, msg.width, channels)
    if enc in BAYER:
        return cv2.cvtColor(a[..., 0], BAYER[enc])
    if enc == 'rgb8':
        return cv2.cvtColor(a, cv2.COLOR_RGB2BGR)
    if enc == 'bgr8':
        return a
    if enc == 'mono8':
        return cv2.cvtColor(a[..., 0], cv2.COLOR_GRAY2BGR)
    return None


def gray_world(bgr):
    means = bgr.reshape(-1, 3).mean(axis=0)
    if means.min() < 1.0:
        return bgr
    gains = np.clip(means.mean() / means, 0.5, 3.0)
    return np.clip(bgr * gains, 0, 255).astype(np.uint8)


def distance_m(a, b):
    dlat = math.radians(b[0] - a[0])
    dlon = math.radians(b[1] - a[1]) * math.cos(math.radians((a[0] + b[0]) / 2))
    return EARTH_R * math.hypot(dlat, dlon)


def mavlink_fields(msg, layout):
    """Unpack a mavros_msgs/Mavlink payload; MAVLink 2 drops trailing zero bytes."""
    raw = b''.join(struct.pack('<Q', w) for w in msg.payload64)[:msg.len]
    return layout.unpack(raw.ljust(layout.size, b'\0')[:layout.size])


def sig(v, digits):
    return float(f'{v:.{digits}g}') if math.isfinite(v) else None


def euler_deg(w, x, y, z):
    """Roll, pitch, yaw in degrees for PX4's NED-to-FRD quaternion (yaw clockwise from north)."""
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return [round(math.degrees(a), 3) for a in (roll, pitch, yaw)]


class DeepGISKeyframePublisher(Node):
    def __init__(self):
        super().__init__('deepgis_keyframe_publisher')

        self.declare_parameter('deepgis_url', 'https://deepgis.org')
        self.declare_parameter('key_file', os.path.expanduser('~/.config/earth-rover/deepgis_vehicle.key'))
        self.declare_parameter('vehicle_id', 'santacruz')
        self.declare_parameter('mavros_namespace', '/mavros')
        self.declare_parameter('image_topic', '/stereo/left/image_raw')
        self.declare_parameter('width', 640)
        self.declare_parameter('jpeg_quality', 60)
        self.declare_parameter('white_balance', True)
        self.declare_parameter('distance_m', 10.0)
        self.declare_parameter('turn_deg', 30.0)
        self.declare_parameter('heartbeat_sec', 30.0)
        self.declare_parameter('min_interval_sec', 5.0)
        self.declare_parameter('max_kbps', 64.0)
        # Camera mount relative to the rover: pitch (negative = down) and horizontal field
        # of view; hfov 0 = unknown (not sent). 61 = santacruz's 6 mm Edmund #33-301 on the
        # 7.07 mm wide Grasshopper3 sensor, nominal until a calibration replaces it.
        self.declare_parameter('pitch_deg', 0.0)
        self.declare_parameter('hfov_deg', 61.0)
        # Lens (and laser) height above flat ground; 0 = unknown (not sent). 62 in on santacruz.
        self.declare_parameter('camera_height_m', 1.575)
        # Spectrometer and laser ranger mounted along this camera's axis; '' = camera only.
        # /spectrometer is [integration_us, N counts, N wavelengths_nm]. fov is the full
        # acceptance cone: 14 deg for the bare f/4 port, which is how it is mounted (25 with
        # a bare 0.22 NA fibre); boresight is where it points in the image, as fractions
        # from the left and top.
        self.declare_parameter('spectrometer_topic', '/spectrometer')
        self.declare_parameter('laser_topic', '/laser_distance')
        self.declare_parameter('spectrometer_fov_deg', spectral_product.BARE_PORT_FOV_DEG)
        self.declare_parameter('boresight_u', 0.5)
        self.declare_parameter('boresight_v', 0.5)
        # Reflectance of the reference panel the instruments are looking at (0.5 for a 50%
        # grey card); 0 = not looking at one. Returns to 0 after reference_hold_sec.
        self.declare_parameter('reference_reflectance', 0.0)
        self.declare_parameter('reference_hold_sec', 120.0)
        # The driver's status for each reading, and where DeepGIS's acquisition advice is
        # passed on to it; '' = neither.
        self.declare_parameter('acquisition_topic', '/spectrometer/acquisition')
        self.declare_parameter('policy_topic', '/spectrometer/policy')
        # MAVROS's raw MAVLink from the FCU, for the EKF pose on each keyframe; '' = none.
        self.declare_parameter('mavlink_topic', '/uas1/mavlink_source')

        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.p = p
        self.url = p('deepgis_url').rstrip('/') + '/label/api/vehicles/frame/'
        self.product_url = p('deepgis_url').rstrip('/') + '/label/api/vehicles/product/'
        self.vehicle = p('vehicle_id')
        with open(os.path.expanduser(p('key_file'))) as f:
            key = f.read().strip()
        self.http = requests.Session()
        self.http.headers.update({'Authorization': f'Bearer {key}', 'Content-Type': 'image/jpeg'})

        self.fix = None
        self.fix_t = 0.0
        self.heading = None
        self.heading_t = 0.0
        self.course = None
        self.course_t = 0.0
        self.speed = None
        self.reference_on = False
        self.reference_until = 0.0

        self.last_pos = None
        self.last_heading = None
        self.last_sent = -math.inf
        self.next_allowed = 0.0
        self.grab = None
        self.grab_t = 0.0
        self.failures = 0
        self.sent = 0
        self.spectrum = None      # (arrival time, message data)
        self.laser = deque(maxlen=LASER_KEEP)
        self.pending = None       # (jpeg, meta, time): a frame waiting for its spectrum
        self.product_failures = 0
        self.products_sent = 0
        self.acquisition = None   # (arrival time, the driver's status)
        self.advice = None        # advice from DeepGIS not yet passed on (set by the uploader thread)
        self.advice_said = None
        self.policy_pub = None
        self.odometry = deque(maxlen=FCU_KEEP)  # (ROS time s, ODOMETRY fields)
        self.estimator = None     # (ROS time s, ESTIMATOR_STATUS fields)
        self.fcu_heard = time.monotonic()
        self.fcu_asked = -math.inf
        self.meta_trimmed = False

        if p('spectrometer_topic'):
            self.create_subscription(Float64MultiArray, p('spectrometer_topic'), self.on_spectrum,
                                     qos_profile_sensor_data)
            if p('acquisition_topic'):
                self.create_subscription(String, p('acquisition_topic'), self.on_acquisition, 10)
            if p('policy_topic'):
                self.policy_pub = self.create_publisher(String, p('policy_topic'), 10)
            if p('laser_topic'):
                self.create_subscription(Float64, p('laser_topic'), self.on_laser, qos_profile_sensor_data)
        ns = p('mavros_namespace').rstrip('/')
        self.create_subscription(NavSatFix, f'{ns}/global_position/raw/fix', self.on_fix, qos_profile_sensor_data)
        self.create_subscription(Float64, f'{ns}/global_position/compass_hdg', self.on_heading, qos_profile_sensor_data)
        self.create_subscription(TwistStamped, f'{ns}/local_position/velocity_local', self.on_velocity,
                                 qos_profile_sensor_data)
        self.interval_cli = None
        if p('mavlink_topic'):
            self.create_subscription(Mavlink, p('mavlink_topic'), self.on_mavlink, qos_profile_sensor_data)
            self.interval_cli = self.create_client(MessageInterval, f'{ns}/set_message_interval')
        self.outbox = queue.Queue(maxsize=1)
        threading.Thread(target=self.uploader, daemon=True).start()
        self.create_timer(1.0, self.tick)
        self.get_logger().info(f'Posting {self.vehicle} keyframes from {p("image_topic")} to {self.url}')

    def on_fix(self, msg):
        if msg.status.status >= 0 and math.isfinite(msg.latitude) and math.isfinite(msg.longitude):
            self.fix, self.fix_t = msg, time.monotonic()

    def on_heading(self, msg):
        self.heading, self.heading_t = float(msg.data), time.monotonic()

    def on_velocity(self, msg):
        v = msg.twist.linear
        self.speed = math.hypot(v.x, v.y)
        if self.speed >= COURSE_MIN_SPEED:
            self.course, self.course_t = math.degrees(math.atan2(v.x, v.y)) % 360.0, time.monotonic()

    def on_mavlink(self, msg):
        if msg.msgid == ODOMETRY_ID:
            t = self.get_clock().now().nanoseconds * 1e-9
            self.odometry.append((t, mavlink_fields(msg, ODOMETRY)))
            self.fcu_heard = time.monotonic()
        elif msg.msgid == ESTIMATOR_STATUS_ID:
            t = self.get_clock().now().nanoseconds * 1e-9
            self.estimator = (t, mavlink_fields(msg, ESTIMATOR_STATUS))

    def ask_for_fcu_streams(self, now):
        """extras.txt on the SD card sets the streams; this covers an FCU that booted without it."""
        if (self.interval_cli is None or now - self.fcu_heard < FCU_SILENT_SEC
                or now - self.fcu_asked < FCU_ASK_EVERY_SEC or not self.interval_cli.service_is_ready()):
            return
        self.fcu_asked = now
        for msg_id, rate in FCU_STREAMS:
            self.interval_cli.call_async(MessageInterval.Request(message_id=msg_id, message_rate=rate))
        self.get_logger().warn('No EKF ODOMETRY from the FCU; asked for the streams again')

    def fcu_pose_at(self, t):
        """The EKF pose nearest ROS time t, as sent in X-Frame-Meta, or None."""
        if not self.odometry:
            return None
        rt, v = min(self.odometry, key=lambda s: abs(s[0] - t))
        if abs(rt - t) > FCU_MATCH_SEC:
            return None
        w, x, y, z = v[4:8]
        pose = {
            'src': 'px4_odometry',
            'dt_s': round(rt - t, 3),
            't_boot_us': v[0],
            'frame_id': v[56], 'child_frame_id': v[57],
            'reset': v[58], 'estimator': v[59], 'quality': v[60],
            'q': [sig(c, 7) for c in (w, x, y, z)],
            'rpy_deg': euler_deg(w, x, y, z) if all(map(math.isfinite, (w, x, y, z))) else None,
            'pos_m': [sig(c, 7) for c in v[1:4]],
            'vel_mps': [sig(c, 5) for c in v[8:11]],
            'rates_rps': [sig(c, 5) for c in v[11:14]],
            'pose_cov': [sig(c, 4) for c in v[14:35]],
            'vel_cov': [sig(c, 4) for c in v[35:56]],
            'mount': {'pitch_deg': float(self.p('pitch_deg')), 'hfov_deg': float(self.p('hfov_deg'))},
        }
        if self.p('camera_height_m') > 0:
            pose['mount']['height_m'] = float(self.p('camera_height_m'))
        fix = self.current_fix()
        if fix is not None and fix.position_covariance_type > 0:
            c = fix.position_covariance
            pose['gps'] = {'h_var_m2': sig(max(c[0], c[4]), 4), 'v_var_m2': sig(c[8], 4),
                           'cov_type': int(fix.position_covariance_type)}
        if self.estimator is not None and abs(self.estimator[0] - t) <= ESTIMATOR_FRESH_SEC:
            e = self.estimator[1]
            pose['ekf'] = {
                'flags': e[9],
                'pos_h_acc_m': sig(e[7], 4), 'pos_v_acc_m': sig(e[8], 4),
                # test ratios: velocity, horizontal and vertical position, magnetometer, height above ground, airspeed
                'ratios': [sig(c, 4) for c in e[1:7]],
            }
        return pose

    def current_heading(self):
        if (self.heading is not None and math.isfinite(self.heading)
                and time.monotonic() - self.heading_t <= HEADING_FRESH_SEC):
            return self.heading
        if self.course is not None and time.monotonic() - self.course_t <= COURSE_KEEP_SEC:
            return self.course
        return None

    def watch_reference(self, now):
        """Start the reference panel mode when the parameter is set, and end it on time."""
        rho = float(self.p('reference_reflectance'))
        if rho <= 0.0:
            self.reference_on = False
            return
        if not self.reference_on:
            self.reference_on = True
            self.reference_until = now + float(self.p('reference_hold_sec'))
            self.last_sent = -math.inf  # read the panel now, not at the next heartbeat
            self.get_logger().info(f'Reference panel mode: readings marked as a panel of reflectance {rho:g} '
                                   f'for {float(self.p("reference_hold_sec")):.0f} s')
        elif now > self.reference_until:
            self.set_parameters([Parameter('reference_reflectance', Parameter.Type.DOUBLE, 0.0)])
            self.reference_on = False
            self.get_logger().info('Reference panel mode off')

    def current_fix(self):
        if self.fix is None or time.monotonic() - self.fix_t > FRESH_SEC:
            return None
        return self.fix

    def due(self, now):
        if now - self.last_sent < self.p('min_interval_sec') or now < self.next_allowed:
            return None
        if now - self.last_sent >= self.p('heartbeat_sec'):
            return 'heartbeat'
        fix = self.current_fix()
        if fix is not None and self.last_pos is not None:
            if distance_m(self.last_pos, (fix.latitude, fix.longitude)) >= self.p('distance_m'):
                return 'distance'
        h = self.current_heading()
        if h is not None and self.last_heading is not None:
            if abs((h - self.last_heading + 180.0) % 360.0 - 180.0) >= self.p('turn_deg'):
                return 'turn'
        return None

    def on_laser(self, msg):
        self.laser.append((time.monotonic(), float(msg.data)))

    def on_acquisition(self, msg):
        try:
            status = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(status, dict):
            self.acquisition = (time.monotonic(), status)

    def acquisition_for(self, t, integration_us):
        """The driver's status for the spectrum that arrived at t, or None. The driver sends
        the status just before the spectrum it describes."""
        if self.acquisition is None:
            return None
        at, status = self.acquisition
        same = abs(float(status.get('integration_us', -1.0)) - float(integration_us)) < 1.0
        return status if same and -STATUS_FRESH_SEC <= t - at <= STATUS_FRESH_SEC else None

    def on_spectrum(self, msg):
        self.spectrum = (time.monotonic(), msg.data)
        if self.pending is not None:
            self.send(self.spectrum)

    def make_product(self, spectrum, frame_t):
        """The spectral product for a reading that arrived at spectrum[0], or None."""
        t, data = spectrum
        n = (len(data) - 1) // 2
        if n < 64:
            return None
        acquisition = self.acquisition_for(t, data[0])
        # a reading may be several scans co-added: it took that many integration times
        took_s = float(data[0]) * 1e-6 * max(1, int((acquisition or {}).get('scans', 1)))
        start = t - took_s - 0.1
        ranges = [r for (lt, r) in self.laser if start <= lt <= t]
        product = spectral_product.build(
            np.asarray(data[1 + n:1 + 2 * n]), np.asarray(data[1:1 + n]), data[0], ranges,
            fov_deg=float(self.p('spectrometer_fov_deg')),
            boresight=(float(self.p('boresight_u')), float(self.p('boresight_v'))),
            camera_hfov_deg=float(self.p('hfov_deg')), acquisition=acquisition)
        if product is not None:
            # when the reading was integrated, in seconds relative to the camera frame
            product['t_rel'] = [round(t - took_s - frame_t, 2), round(t - frame_t, 2)]
            rho = float(self.p('reference_reflectance'))
            if 0.0 < rho <= 1.5:
                product['reference'] = {'reflectance': rho}
        return product

    def send(self, spectrum):
        """Queue the pending frame, with the product from this spectrum if there is one."""
        body, meta, frame_t = self.pending
        self.pending = None
        product = None
        if spectrum is not None:
            try:
                product = self.make_product(spectrum, frame_t)
            except Exception as e:  # a bad reading must not cost the frame
                self._product_failed(f'{type(e).__name__}: {e}')
        try:
            self.outbox.put_nowait((body, meta, product))
        except queue.Full:
            pass

    def pass_on_advice(self):
        advice, self.advice = self.advice, None
        if advice is None or self.policy_pub is None:
            return
        self.policy_pub.publish(String(data=json.dumps(advice, separators=(',', ':'))))
        said = (advice.get('target'), advice.get('band'), advice.get('window_ms'), advice.get('source'))
        if said != self.advice_said:
            self.advice_said = said
            self.get_logger().info('Acquisition advice from DeepGIS passed to the spectrometer: %s' % json.dumps(advice))

    def tick(self):
        now = time.monotonic()
        self.pass_on_advice()
        self.ask_for_fcu_streams(now)
        self.watch_reference(now)
        if self.pending is not None and now - self.pending[2] > SPECTRUM_WAIT_SEC:
            self.send(None)
        if self.grab is not None:
            if now - self.grab_t > GRAB_TIMEOUT_SEC:
                self.destroy_subscription(self.grab)
                self.grab = None
                self.last_sent = now  # no camera: wait a full interval before trying again
                self._failed(f'no image on {self.p("image_topic")} within {GRAB_TIMEOUT_SEC:.0f} s')
            return
        reason = self.due(now)
        if reason is None or self.outbox.full() or self.pending is not None:
            return
        qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.grab_reason = reason
        self.grab_t = now
        self.grab = self.create_subscription(Image, self.p('image_topic'), self.on_image, qos)

    def on_image(self, msg):
        if self.grab is None:
            return
        self.destroy_subscription(self.grab)
        self.grab = None
        now = time.monotonic()
        self.last_sent = now
        fix = self.current_fix()
        heading = self.current_heading()
        if fix is not None:
            self.last_pos = (fix.latitude, fix.longitude)
        if heading is not None:
            self.last_heading = heading

        bgr = to_bgr(msg)
        if bgr is None:
            self._failed(f'unsupported image encoding {msg.encoding}')
            return
        w = int(self.p('width'))
        if 0 < w < bgr.shape[1]:
            bgr = cv2.resize(bgr, (w, round(bgr.shape[0] * w / bgr.shape[1])), interpolation=cv2.INTER_AREA)
        if self.p('white_balance'):
            bgr = gray_world(bgr)
        ok, jpg = cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, int(self.p('jpeg_quality'))])
        if not ok:
            self._failed('JPEG encoding failed')
            return

        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        meta = {'vehicle': self.vehicle, 'captured': stamp if stamp > 1e9 else time.time(),
                'gimbal_pitch_deg': float(self.p('pitch_deg')), 'trigger': self.grab_reason}
        if self.p('hfov_deg') > 0:
            meta['hfov_deg'] = float(self.p('hfov_deg'))
        if fix is not None:
            meta['lat'], meta['lon'] = fix.latitude, fix.longitude
            if math.isfinite(fix.altitude):
                meta['alt_amsl'] = fix.altitude
        if heading is not None:
            meta['heading_deg'] = heading
        if self.speed is not None and math.isfinite(self.speed):
            meta['speed_mps'] = self.speed
        fcu = self.fcu_pose_at(meta['captured'])
        if fcu is not None:
            meta['fcu_pose'] = fcu
            if len(json.dumps(meta, separators=(',', ':'))) > META_MAX:
                del meta['fcu_pose']
                if not self.meta_trimmed:
                    self.meta_trimmed = True
                    self.get_logger().warn('fcu_pose left off a keyframe: X-Frame-Meta would be too long')
        body = jpg.tobytes()
        self.next_allowed = now + len(body) * 8 / (max(1.0, float(self.p('max_kbps'))) * 1000.0)
        self.pending = (body, meta, now)
        if self.spectrum is None or now - self.spectrum[0] > SPECTRUM_FRESH_SEC:
            self.send(None)  # no spectrometer running: the frame goes alone, now
        # otherwise the next reading is the one integrated across this frame: on_spectrum sends both

    def uploader(self):
        while True:
            body, meta, product = self.outbox.get()
            try:
                r = self.http.post(self.url, data=body,
                                   headers={'X-Frame-Meta': json.dumps(meta, separators=(',', ':'))}, timeout=15.0)
            except requests.RequestException as e:
                self._failed(f'{type(e).__name__}: {e}')
                continue
            if r.status_code != 200:
                self._failed(f'HTTP {r.status_code}: {r.text[:200]}')
                continue
            self.sent += 1
            if self.failures or self.sent == 1:
                self.get_logger().info(f'DeepGIS accepted keyframe ({len(body)} B, {meta["trigger"]})')
            self.failures = 0
            if product is not None:
                self.post_product(product, meta)

    def post_product(self, product, meta):
        payload = json.dumps({'vehicle': self.vehicle, 'product': 'spectrum', 'captured': meta['captured'],
                              'data': product}, separators=(',', ':'))
        try:
            r = self.http.post(self.product_url, data=payload, headers={'Content-Type': 'application/json'},
                               timeout=15.0)
        except requests.RequestException as e:
            self._product_failed(f'{type(e).__name__}: {e}')
            return
        if r.status_code != 200:
            self._product_failed(f'HTTP {r.status_code}: {r.text[:200]}')
            return
        self.products_sent += 1
        if self.product_failures or self.products_sent == 1:
            self.get_logger().info(f'DeepGIS accepted spectral product ({len(payload)} B)')
        self.product_failures = 0
        try:
            advice = r.json().get('advice')
        except ValueError:
            advice = None
        if isinstance(advice, dict):
            self.advice = advice  # published by tick, on the executor's thread

    def _product_failed(self, why):
        self.product_failures += 1
        if self.product_failures in (1, 10) or self.product_failures % 60 == 0:
            self.get_logger().warn(f'Spectral product not sent ({self.product_failures}x): {why}')

    def _failed(self, why):
        self.failures += 1
        if self.failures in (1, 10) or self.failures % 60 == 0:
            self.get_logger().warn(f'Keyframe not sent ({self.failures}x): {why}')


def main(args=None):
    rclpy.init(args=args)
    node = DeepGISKeyframePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
