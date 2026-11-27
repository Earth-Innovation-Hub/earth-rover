#!/usr/bin/env python3
"""
Spectrometer publisher (Ocean Optics, through SeaBreeze).

Publishes std_msgs/Float64MultiArray [integration_us, N counts, N wavelengths_nm] on
`topic`, as before. With auto_integration it also sets the exposure itself:

- After every reading it picks the integration time that puts the brightest pixels of
  the policy's band at `target` of full scale, so the detector stops clipping in sun
  and stops starving in shade. The first value comes from integration_time_micros and
  it never goes above max_integration_micros.
- A short integration leaves most of the half second between messages unused, so it
  co-adds as many scans as fit in the policy's window and publishes their mean. A pixel
  that clipped in any scan is published at full scale, so clipping stays visible.
  integration_us in the message is the time of one scan.

The policy {target, band [lo, hi] nm, window_ms} has defaults from the parameters and
can be replaced by a JSON message on policy_topic, for instance from DeepGIS through
deepgis_keyframe_publisher.py. Every field is clamped here, and a policy that is not
renewed within its ttl_s falls back to the defaults. What was used for each message
goes out as JSON on status_topic, which is worth recording with the spectra.
"""

import json
import time

import numpy as np
import rclpy
import seabreeze.spectrometers as sb
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, MultiArrayDimension, String

CLIP_COUNTS = 64500.0      # the 16-bit ADC tops out at 65535; the response bends just below
FULL_COUNTS = 65535.0
# The brightest few pixels of a band are ignored as outliers (this Flame's pixel 1, at
# 178 nm, reads 28425 whatever the light).
HOT_PIXELS = 4
DEADBAND = 0.10            # leave the exposure alone within 10 % of the target
MIN_BAND_NM = 20.0
TARGET_LIMITS = (0.3, 0.9)
WINDOW_LIMITS_MS = (20.0, 500.0)
MAX_SCANS = 64


def baseline(wl, counts):
    """Counts with no light: the median below 280 nm, where no daylight reaches the ground."""
    dark = (wl >= 200.0) & (wl <= 280.0)
    return float(np.median(counts[dark])) if dark.sum() >= 20 else float(np.percentile(counts, 2))


def band_peak(wl, counts, band):
    """(peak counts, clipped share) of the band; the peak skips HOT_PIXELS outliers."""
    sel = counts[(wl >= band[0]) & (wl <= band[1])]
    if sel.size <= HOT_PIXELS:
        sel = counts
    peak = float(np.partition(sel, -HOT_PIXELS - 1)[-HOT_PIXELS - 1])
    return peak, float((sel >= CLIP_COUNTS).mean())


def next_integration(wl, counts, t_us, target, band, lo_us, hi_us):
    """The integration time (us) for the next scan, from one scan taken at t_us."""
    peak, clipped = band_peak(wl, counts, band)
    if peak >= CLIP_COUNTS:
        # the true level is unknown: step down, harder when much of the band is clipped
        scale = 0.25 if clipped > 0.2 else 0.5
    else:
        dark = baseline(wl, counts)
        frac = max(peak - dark, 1.0) / (CLIP_COUNTS - dark)
        scale = min(4.0, max(0.25, target / frac))
        if abs(scale - 1.0) < DEADBAND:
            scale = 1.0
    return float(min(hi_us, max(lo_us, t_us * scale)))


def clean_policy(raw, defaults, wl_range):
    """A policy dict with every field inside its limits; fields missing or invalid in raw
    keep their default."""
    out = dict(defaults)
    if not isinstance(raw, dict):
        return out
    num = lambda v: isinstance(v, (int, float)) and not isinstance(v, bool) and np.isfinite(v)  # noqa: E731
    if num(raw.get('target')):
        out['target'] = float(min(TARGET_LIMITS[1], max(TARGET_LIMITS[0], raw['target'])))
    band = raw.get('band')
    if isinstance(band, (list, tuple)) and len(band) == 2 and all(num(v) for v in band):
        lo, hi = max(wl_range[0], float(band[0])), min(wl_range[1], float(band[1]))
        if hi - lo >= MIN_BAND_NM:
            out['band'] = [lo, hi]
    if num(raw.get('window_ms')):
        out['window_ms'] = float(min(WINDOW_LIMITS_MS[1], max(WINDOW_LIMITS_MS[0], raw['window_ms'])))
    for key, limit in (('source', 40), ('reason', 200)):
        if isinstance(raw.get(key), str):
            out[key] = ' '.join(raw[key].split())[:limit]
    return out


class SpectrometerPublisher(Node):

    def __init__(self):
        super().__init__('spectrometer_data_publisher')
        self.declare_parameter('topic', 'spectrometer')
        self.declare_parameter('integration_time_micros', 500_000)
        self.declare_parameter('publish_period_sec', 0.1)
        self.declare_parameter('auto_integration', False)
        self.declare_parameter('min_integration_micros', 2_000)
        self.declare_parameter('max_integration_micros', 500_000)
        self.declare_parameter('min_publish_interval_sec', 0.5)   # with auto: at most 2 messages a second
        self.declare_parameter('target_peak', 0.8)
        self.declare_parameter('band_nm', [300.0, 874.0])
        self.declare_parameter('window_ms', 400.0)
        # scans dropped after a change of integration time: the Flame returns one more scan
        # taken at the old time (measured), which would otherwise be published as the new
        self.declare_parameter('settle_scans', 1)
        self.declare_parameter('policy_topic', 'spectrometer/policy')
        self.declare_parameter('status_topic', 'spectrometer/acquisition')
        self.declare_parameter('policy_timeout_sec', 900.0)

        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.p = p
        topic = p('topic')
        self.auto = bool(p('auto_integration'))
        timer_period = p('publish_period_sec') if p('publish_period_sec') > 0.0 else 0.1
        self.timer_period = timer_period

        self.publisher_ = self.create_publisher(Float64MultiArray, topic, 10)
        self.status_pub = self.create_publisher(String, p('status_topic'), 10)
        self.spec = sb.Spectrometer.from_serial_number()
        self.wl = np.array(self.spec.wavelengths(), dtype=np.double)
        device_lo, device_hi = self.spec.integration_time_micros_limits
        self.lo_us = float(max(device_lo, p('min_integration_micros')))
        self.hi_us = float(min(device_hi, max(self.lo_us, p('max_integration_micros'))))
        self.integration = float(min(self.hi_us, max(self.lo_us, p('integration_time_micros'))))
        self.spec.integration_time_micros(int(self.integration))

        self.defaults = clean_policy(
            {'target': p('target_peak'), 'band': list(p('band_nm')), 'window_ms': p('window_ms')},
            {'target': 0.8, 'band': [float(self.wl[0]), float(self.wl[-1])], 'window_ms': 400.0,
             'source': 'default', 'reason': ''},
            (float(self.wl[0]), float(self.wl[-1])))
        self.policy = dict(self.defaults)
        self.policy_until = 0.0
        self.settle = 0
        self.last_pub = 0.0
        if self.auto:
            self.create_subscription(String, p('policy_topic'), self.on_policy, 10)
        self.timer = self.create_timer(timer_period, self.timer_callback)

        self.get_logger().info(
            f'Spectrometer publisher: topic={topic!r}, integration={self.integration:.0f} us, '
            f'period={timer_period} s, auto_integration={self.auto} '
            f'({self.lo_us:.0f}-{self.hi_us:.0f} us)')

    def on_policy(self, msg):
        try:
            raw = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(raw, dict):
            return
        policy = clean_policy(raw, self.defaults, (float(self.wl[0]), float(self.wl[-1])))
        if policy['source'] == 'default':
            policy['source'] = 'external'
        ttl = raw.get('ttl_s')
        ttl = float(ttl) if isinstance(ttl, (int, float)) and not isinstance(ttl, bool) and ttl > 0 else 60.0
        self.policy_until = time.monotonic() + min(ttl, float(self.p('policy_timeout_sec')))
        if any(policy[k] != self.policy[k] for k in ('target', 'band', 'window_ms')):
            self.get_logger().info(
                f'Acquisition policy from {policy["source"]}: target {policy["target"]:.2f} in '
                f'{policy["band"][0]:.0f}-{policy["band"][1]:.0f} nm, window {policy["window_ms"]:.0f} ms. '
                f'{policy["reason"]}')
        self.policy = policy

    def set_integration(self, t_us):
        t_us = float(int(round(t_us)))
        if abs(t_us - self.integration) < 0.05 * self.integration:
            return
        self.spec.integration_time_micros(int(t_us))
        self.integration = t_us
        self.settle = int(self.p('settle_scans'))

    def read(self):
        return np.array(self.spec.intensities(), dtype=np.double)

    def timer_callback(self):
        try:
            if not self.auto:
                self.publish(self.read(), 1, None)
                return
            now = time.monotonic()
            if self.policy['source'] != 'default' and now > self.policy_until:
                self.get_logger().info('Acquisition policy expired: back to the defaults')
                self.policy = dict(self.defaults)
            while self.settle > 0:      # a scan begun under the old integration time
                self.read()
                self.settle -= 1
            # hold the message rate: start so that the reading ends one interval after the last
            scans = self.scans_for(self.integration)
            wait = (self.last_pub + float(self.p('min_publish_interval_sec'))
                    - (time.monotonic() + scans * self.integration * 1e-6))
            if wait > self.timer_period:
                return
            if wait > 0.0:
                time.sleep(wait)
            total = np.zeros_like(self.wl)
            clipped = np.zeros(self.wl.shape, dtype=bool)
            for _ in range(scans):
                last = self.read()
                total += last
                clipped |= last >= CLIP_COUNTS
            mean = np.where(clipped, FULL_COUNTS, total / scans)
            used = self.integration
            peak, _ = band_peak(self.wl, mean, self.policy['band'])
            self.publish(mean, scans, peak)
            self.set_integration(next_integration(
                self.wl, last, used, self.policy['target'], self.policy['band'],
                self.lo_us, min(self.hi_us, self.policy['window_ms'] * 1000.0)))
        except Exception as exception:
            self.get_logger().error(f'Exception in timer_callback: {exception}')

    def scans_for(self, t_us):
        return int(min(MAX_SCANS, max(1, (self.policy['window_ms'] * 1000.0) // t_us)))

    def publish(self, counts, scans, peak):
        # the status goes first, so a subscriber to both has it when the spectrum arrives
        status = {'integration_us': round(self.integration), 'scans': scans, 'auto': self.auto}
        if self.auto:
            dark = baseline(self.wl, counts)
            status.update(
                target=round(self.policy['target'], 2), band=[round(v) for v in self.policy['band']],
                window_ms=round(self.policy['window_ms']), source=self.policy['source'],
                reason=self.policy['reason'],
                band_peak=round(min(1.0, max(0.0, (peak - dark) / (CLIP_COUNTS - dark))), 3))
        self.status_pub.publish(String(data=json.dumps(status, separators=(',', ':'))))
        data = np.concatenate(([self.integration], counts, self.wl))
        msg = Float64MultiArray()
        msg.layout.dim = [MultiArrayDimension()]
        msg.layout.dim[0].size = data.size
        msg.layout.dim[0].stride = 1
        msg.layout.dim[0].label = 'spectrometer_data'
        msg.data = data.tolist()
        self.publisher_.publish(msg)
        self.last_pub = time.monotonic()


def main(args=None):
    rclpy.init(args=args)
    node = SpectrometerPublisher()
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
