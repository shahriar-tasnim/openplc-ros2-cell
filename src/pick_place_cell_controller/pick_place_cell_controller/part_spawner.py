#!/usr/bin/env python3
"""
part_spawner.py -- parcel feeder for the sorting cell.

All 36 parcels (cube_0..cube_35) are pre-spawned in the world magazine.
This node feeds them one at a time to the conveyor in a SHUFFLED order, so
parcels arrive with mixed labels and the sorter visibly routes them to
different pallets (A / B / C / REJECT) rather than filling one pallet first.

Advances only after a complete robot cycle (busy -> done), so it cannot
race ahead of the cell.
"""
import random
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String
from geometry_msgs.msg import Pose
from ros_gz_interfaces.srv import SetEntityPose
from ros_gz_interfaces.msg import Entity

FEED = (0.45, -0.85, 0.44)     # conveyor feed point
NUM_PARCELS = 36
SHUFFLE = True                 # set False to feed 0,1,2,... in order
SEED = None                    # set an int for a repeatable demo order
DEFECT_IDS = {3, 9, 17, 22, 28, 34}


class PartSpawner(Node):
    def __init__(self):
        super().__init__("part_spawner")
        # [experiment kit] seed >= 0 gives a repeatable parcel order (-1 = random)
        self.declare_parameter("seed", -1)
        seed = int(self.get_parameter("seed").value)
        self.order = list(range(NUM_PARCELS))
        if SHUFFLE:
            random.Random(None if seed < 0 else seed).shuffle(self.order)
        self.idx = -1              # position in the shuffled order
        self.saw_busy = False
        self.prev_done = False
        self.started = False

        # [experiment kit] feed the first parcel only once the nodes that need /cell/active_part
        # (conveyor, sorter, grasp manager) are connected: a message published before a
        # subscriber is discovered is lost, and a conveyor that missed it never moves the parcel.
        self.declare_parameter("wait_for_nodes", ["conveyor_node", "sorter", "grasp_manager"])
        self.declare_parameter("min_subscribers", 3)       # used only if the node names cannot be read
        self.declare_parameter("settle_s", 1.5)
        self.declare_parameter("max_wait_s", 30.0)
        self.min_subs = int(self.get_parameter("min_subscribers").value)
        self.wait_nodes = set(self.get_parameter("wait_for_nodes").value)
        self.settle_s = float(self.get_parameter("settle_s").value)
        self.max_wait_s = float(self.get_parameter("max_wait_s").value)
        self.t_start, self.ready_since, self.last_wait_log = time.monotonic(), None, 0.0

        self.cli = self.create_client(SetEntityPose, "/world/cell_world/set_pose")
        self.active_pub = self.create_publisher(String, "/cell/active_part", 10)
        self.create_subscription(Bool, "/cell/robot_busy", self.on_busy, 10)
        self.create_subscription(Bool, "/cell/robot_done", self.on_done, 10)
        self.create_timer(0.5, self.startup)
        self.get_logger().info(
            f"Feeder ready | {'shuffled' if SHUFFLE else 'sequential'} order: "
            f"{self.order[:8]}...")

    def startup(self):
        if self.started:
            return
        now = time.monotonic()
        service = self.cli.service_is_ready()
        subs = self.active_pub.get_subscription_count()
        try:                       # which nodes have discovered subscriptions on /cell/active_part
            names = {i.node_name for i in self.get_subscriptions_info_by_topic("/cell/active_part")}
            missing = sorted(self.wait_nodes - names)
            connected = not missing
        except Exception:
            missing, connected = [], subs >= self.min_subs
        if service and connected:
            if self.ready_since is None:
                self.ready_since = now
            if now - self.ready_since < self.settle_s:      # let late subscribers (e.g. a recorder) match
                return
        elif now - self.t_start < self.max_wait_s or not service:
            if now - self.last_wait_log > 5.0:
                self.get_logger().info(
                    f"Waiting before the first parcel: set_pose service "
                    f"{'ready' if service else 'NOT ready'}, {subs} subscribers on /cell/active_part"
                    + (f", still missing {', '.join(missing)}" if missing else ""))
                self.last_wait_log = now
            return
        else:
            self.get_logger().warn(f"/cell/active_part subscribers still missing after {self.max_wait_s:.0f} s "
                                   f"({', '.join(missing) or f'{subs}/{self.min_subs}'}); feeding anyway")
        self.idx = 0
        self.feed(self.order[self.idx])
        self.started = True

    def on_busy(self, msg):
        if msg.data:
            self.saw_busy = True

    def on_done(self, msg):
        rising = msg.data and not self.prev_done
        self.prev_done = msg.data
        if not rising or not self.saw_busy:
            return
        self.saw_busy = False
        if self.idx + 1 >= NUM_PARCELS:
            self.get_logger().info("All 36 parcels processed")
            return
        self.idx += 1
        self.feed(self.order[self.idx])

    def feed(self, n):
        if not self.cli.service_is_ready() and \
           not self.cli.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn("set_pose not available")
            return
        req = SetEntityPose.Request()
        req.entity = Entity(); req.entity.name = f"cube_{n}"
        req.entity.type = Entity.MODEL
        p = Pose()
        p.position.x = float(FEED[0]); p.position.y = float(FEED[1])
        p.position.z = float(FEED[2]); p.orientation.w = 1.0
        req.pose = p
        self.cli.call_async(req)
        self.active_pub.publish(String(data=f"cube_{n}"))
        if n in DEFECT_IDS:
            dest = "REJECT"
        else:
            dest = "A" if n <= 11 else ("B" if n <= 23 else "C")
        self.get_logger().info(
            f"Fed cube_{n} (label {n} -> pallet {dest})  "
            f"[{self.idx+1}/{NUM_PARCELS}]")


def main(args=None):
    rclpy.init(args=args)
    node = PartSpawner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
