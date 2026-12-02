#!/usr/bin/env python3
"""Drive a fixed waypoint tour through the executor (one goto per leg, next on "arrived").

The executor ignores cycles it has completed, so each run takes its own cycle range; the current leg
is resent every few seconds (as a repeat) because a goto published before the route exists is lost.

A stand-in for the exploration policy while the map is being tested. Waypoints are NED metres from home:
  tour.py --ros-args -p ns:=/<callsign> -p waypoints:="[n0, e0, n1, e1, ...]" """
import json, time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class Tour(Node):
    def __init__(self):
        super().__init__('rover_tour')
        ns = self.declare_parameter('ns', '/rover').value.rstrip('/')
        w = list(self.declare_parameter('waypoints', [0.0, 0.0]).value)
        self.wps = [(w[i], w[i + 1]) for i in range(0, len(w) - 1, 2)]
        self.timeout = float(self.declare_parameter('leg_timeout_s', 240.0).value)
        self.pub = self.create_publisher(String, f'{ns}/mission_supervisor/command', 10)
        self.create_subscription(String, f'{ns}/mission_supervisor/event', self.on_event, 10)
        self.i, self.t_leg, self.t_sent, self.done = -1, 0.0, 0.0, False
        self.base = int(time.time()) % 100000 * 100
        self.create_timer(1.0, self.tick)

    def send(self, repeat=False):
        n, e = self.wps[self.i]
        cmd = {'type': 'goto', 'target_id': f'tour_{self.i}', 'cycle': self.base + self.i + 1,
               'new_mission': self.i == 0, 'n': n, 'e': e, 'arrive_radius_m': 2.0}
        if repeat:
            cmd['repeat'] = True
        self.pub.publish(String(data=json.dumps(cmd)))
        self.t_sent = time.time()
        if not repeat:
            self.t_leg = self.t_sent
            self.get_logger().info(f'leg {self.i + 1}/{len(self.wps)} -> n {n:.1f} e {e:.1f}')

    def next(self):
        self.i += 1
        if self.i >= len(self.wps):
            self.pub.publish(String(data=json.dumps({'type': 'hold', 'reason': 'tour done'})))
            self.get_logger().info('tour done')
            self.done = True
            return
        self.send()

    def on_event(self, m):
        try:
            ev = json.loads(m.data)
        except ValueError:
            return
        if ev.get('target_id') == f'tour_{self.i}' and ev.get('type') == 'arrived':
            self.next()
        elif ev.get('type') == 'failed':
            self.get_logger().warning(f"leg {self.i + 1} failed: {ev.get('reason')}; skipping")
            self.next()

    def tick(self):
        if self.i < 0 and time.time() > 0:
            self.next()
        elif not self.done and time.time() - self.t_leg > self.timeout:
            self.get_logger().warning(f'leg {self.i + 1} timed out; skipping')
            self.next()
        elif not self.done and time.time() - self.t_sent > 5.0:
            self.send(repeat=True)


def main():
    rclpy.init()
    n = Tour()
    while rclpy.ok() and not n.done:
        rclpy.spin_once(n, timeout_sec=0.5)
    time.sleep(2)


if __name__ == '__main__':
    main()
