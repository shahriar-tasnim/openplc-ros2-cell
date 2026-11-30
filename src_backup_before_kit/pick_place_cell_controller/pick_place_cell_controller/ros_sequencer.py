#!/usr/bin/env python3
"""
ros_sequencer.py -- ROS 2 port of the OpenPLC cell program, for a no-PLC baseline.

[experiment kit] Runs the same state machine as the IEC 61131-3 program
openplc_ros2_pick_place (states 0 IDLE, 10 WAIT FOR PART, 20 CHECK PERMISSIVES,
30 SEND START, 40 WAIT FOR ROBOT, 50 CYCLE COMPLETE, 900 FAULT; the same permissives,
fault codes, 60 s robot timeout and 30 s part timeout) as a cyclic scan inside a ROS
node, and talks to the same /cell topics the Modbus bridge uses. With
controller:=ros the launch starts this node instead of the Modbus bridge, so OpenPLC
and Modbus TCP drop out of the loop while everything else stays identical. Comparing
the two measures what the PLC integration costs.

Like a PLC it works on a scan: read inputs (latest topic values), evaluate, write
outputs, every `scan_period` seconds of wall time (set it to your OpenPLC task
interval for a like-for-like comparison). The self-test branch of the PLC program is
not ported (it is disabled in the program).
"""
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String

from .cell_logic import INPUTS, INPUT_DEFAULTS, CellLogic


class RosSequencer(Node):
    def __init__(self):
        super().__init__("ros_sequencer")
        self.declare_parameter("scan_period", 0.02)
        self.declare_parameter("robot_timeout", 60.0)
        self.declare_parameter("part_timeout", 30.0)
        g = lambda n: float(self.get_parameter(n).value)          # noqa: E731
        self.logic = CellLogic(g("robot_timeout"), g("part_timeout"))
        self.x = {k: INPUT_DEFAULTS.get(k, False) for k in INPUTS}
        for k in INPUTS:
            self.create_subscription(Bool, f"/cell/{k}", self._setter(k), 10)
        self.pubs = {k: self.create_publisher(Bool, f"/cell/{k}", 10) for k in self.logic.out}
        self.status_pub = self.create_publisher(String, "/cell/modbus_bridge_status", 10)
        self.prev = None
        self.create_timer(max(0.002, g("scan_period")), self.scan)
        self.get_logger().info(f"ROS-only sequencer running (scan {g('scan_period') * 1000:.0f} ms); "
                               "OpenPLC and the Modbus bridge are not used")

    def _setter(self, key):
        def cb(msg):
            self.x[key] = bool(msg.data)
        return cb

    def scan(self):
        out = self.logic.scan(dict(self.x), time.monotonic())
        for k, v in out.items():
            self.pubs[k].publish(Bool(data=bool(v)))
        sig = (self.logic.state, tuple(out.values()))
        if sig != self.prev:
            m = String()
            m.data = (f"controller=ros state={self.logic.state} fault={self.logic.fault_code} "
                      f"coils={[int(v) for v in out.values()]} | home={int(self.x['robot_home'])} "
                      f"busy={int(self.x['robot_busy'])} done={int(self.x['robot_done'])} "
                      f"fault={int(self.x['robot_fault'])}")
            self.status_pub.publish(m)
            self.prev = sig


def main(args=None):
    rclpy.init(args=args)
    node = RosSequencer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
