#!/usr/bin/env python3
"""
rtf_monitor.py -- measure the simulator's real-time factor (RTF) once per second.

[experiment kit] Subscribes to /clock (simulation time) and compares its advance with
the wall clock over a sliding window. Publishes /cell/rtf (std_msgs/Float64) every
`period` seconds of WALL time, so the value is recorded in the rosbag and the
campaign runner can check it during a run.

    RTF = (sim time elapsed) / (wall time elapsed)

Run it WITHOUT use_sim_time (the default): its own timer must tick in wall time.
"""
import time
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Float64


class RtfMonitor(Node):
    def __init__(self):
        super().__init__("rtf_monitor")
        self.declare_parameter("period", 1.0)   # s of wall time between publications
        self.declare_parameter("window", 2.0)   # s of wall time averaged
        self.declare_parameter("warn_below", 0.8)
        self.samples = deque()                   # (wall_s, sim_s)
        qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(Clock, "/clock", self.on_clock, qos)
        self.pub = self.create_publisher(Float64, "/cell/rtf", 10)
        self.create_timer(float(self.get_parameter("period").value), self.tick)
        self.last_warn = 0.0
        self.get_logger().info("RTF monitor ready | publishing /cell/rtf")

    def on_clock(self, msg):
        wall = time.monotonic()
        sim = msg.clock.sec + msg.clock.nanosec * 1e-9
        self.samples.append((wall, sim))
        horizon = wall - 3.0 * float(self.get_parameter("window").value)
        while self.samples and self.samples[0][0] < horizon:
            self.samples.popleft()

    def tick(self):
        if len(self.samples) < 2:
            return
        now = self.samples[-1][0]
        window = float(self.get_parameter("window").value)
        old = next((s for s in self.samples if s[0] >= now - window), self.samples[0])
        new = self.samples[-1]
        dw = new[0] - old[0]
        if dw <= 0.05:
            return
        rtf = (new[1] - old[1]) / dw
        self.pub.publish(Float64(data=float(rtf)))
        if rtf < float(self.get_parameter("warn_below").value) and now - self.last_warn > 10.0:
            self.last_warn = now
            self.get_logger().warn(f"Simulation running at RTF {rtf:.2f}")


def main(args=None):
    rclpy.init(args=args)
    node = RtfMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
