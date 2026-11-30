#!/usr/bin/env python3
"""Vacuum-gripper simulation using the existing TF/set_pose parcel follower.

Vacuum ON from gazebo_robot after PICK succeeds -> proximity-check cup against
nominal pick location -> latch relative tool pose -> publish attached=True.
Vacuum OFF after PLACE_AT succeeds -> queue parcel pose to pallet slot ->
publish attached=False only after Gazebo acknowledges release placement.
This models grasp state and visual attachment, not pressure or contact physics.
"""
import math
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String
from geometry_msgs.msg import Pose
from ros_gz_interfaces.srv import SetEntityPose
from ros_gz_interfaces.msg import Entity
from tf2_ros import Buffer, TransformListener

from pick_place_cell_controller import sort_destinations as sd

PICK_XY = (0.45, -0.20)
Z_BELT = 0.44
TICK = 0.02                       # 50 Hz following
SET_POSE_SRV = "/world/cell_world/set_pose"

# The UR5e model is spawned by cell_sim.launch.py at z=0.40.  robot_state_publisher
# knows the arm kinematics but not the Gazebo spawn translation, so use
# base_link->tool0 TF and add this fixed world offset.
ROBOT_SPAWN_XYZ = (0.0, 0.0, 0.40)
TOOL_FRAME = "tool0"
BASE_FRAME = "base_link"
CUP_TOOL_OFFSET_Z = 0.12  # same tool extension as current baked poses


def _q_normalize(q):
    n = math.sqrt(sum(v * v for v in q))
    if n < 1e-12:
        return (0.0, 0.0, 0.0, 1.0)
    return tuple(v / n for v in q)


def _q_conjugate(q):
    x, y, z, w = q
    return (-x, -y, -z, w)


def _q_multiply(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def _q_rotate(q, v):
    """Rotate 3-vector v by quaternion q=(x,y,z,w)."""
    q = _q_normalize(q)
    vx, vy, vz = v
    r = _q_multiply(_q_multiply(q, (vx, vy, vz, 0.0)), _q_conjugate(q))
    return (r[0], r[1], r[2])


class GraspManager(Node):
    def __init__(self):
        super().__init__("grasp_manager")

        self.active_part = "cube_0"
        self.destination = "REJECT"
        self.cycle_dest = "REJECT"
        self.counts = {"A": 0, "B": 0, "C": 0, "REJECT": 0}

        self.last_status = None
        self.holding = False
        self.vacuum_enabled = False
        self.vacuum_attached = False
        self.release_pending = False
        self.release_target = None
        self.grasp_part = None
        self.current_pose_is_release = False
        self.last_grasp_warning = 0.0
        self.grasp_offset_tool = (0.0, 0.0, 0.0)
        self.orientation_offset = (0.0, 0.0, 0.0, 1.0)
        self.tf_warned = False

        # Use a latest-pose queue rather than firing unlimited async service
        # calls.  If Gazebo takes longer than one 20 ms tick, intermediate
        # poses are simply replaced by the newest one.
        self.pose_request_in_flight = False
        self.queued_pose = None

        self.declare_parameter("cup_offset_z", CUP_TOOL_OFFSET_Z)
        self.declare_parameter("vacuum_xy_tolerance", 0.09)
        self.declare_parameter("vacuum_z_tolerance", 0.12)
        self.vacuum_attached_pub = self.create_publisher(
            Bool, "/cell/vacuum_attached", 10)
        self.create_subscription(
            Bool, "/cell/vacuum_enable", self.on_vacuum_enable, 10)

        self.cli = self.create_client(SetEntityPose, SET_POSE_SRV)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(String, "/cell/active_part", self.on_active, 10)
        self.create_subscription(String, "/cell/destination", self.on_dest, 10)
        self.create_subscription(String, "/cell/sort_decision", self.on_sort_decision, 10)
        self.create_subscription(String, "/cell/robot_status", self.on_status, 10)
        self.create_timer(TICK, self.update)
        self.create_timer(0.1, self.publish_vacuum_state)

        self.get_logger().info(
            "Vacuum manager ready | tool0 attachment at 50 Hz | "
            "waiting for /cell/vacuum_enable")

    def on_active(self, msg):
        # Do not allow the feeder to change the carried/releasing entity name.
        self.active_part = msg.data

    def on_dest(self, msg):
        if msg.data in self.counts:
            self.destination = msg.data

    def on_sort_decision(self, msg):
        """Use the exact same latched route event as the robot node."""
        for tok in msg.data.split():
            if tok.startswith("dest="):
                dest = tok.split("=", 1)[1]
                if dest in self.counts:
                    self.destination = dest
                return

    def slot_for_cycle(self):
        return sd.slot(self.cycle_dest, self.counts[self.cycle_dest])

    def tool_pose_world(self):
        """Return ((x,y,z), (qx,qy,qz,qw)) for tool0 in Gazebo world."""
        try:
            t = self.tf_buffer.lookup_transform(
                BASE_FRAME, TOOL_FRAME, rclpy.time.Time())
        except Exception as exc:
            if not self.tf_warned:
                self.get_logger().warn(
                    f"Waiting for {BASE_FRAME}->{TOOL_FRAME} TF: {exc}")
                self.tf_warned = True
            return None

        self.tf_warned = False
        tr = t.transform.translation
        ro = t.transform.rotation
        pos = (
            tr.x + ROBOT_SPAWN_XYZ[0],
            tr.y + ROBOT_SPAWN_XYZ[1],
            tr.z + ROBOT_SPAWN_XYZ[2],
        )
        q = _q_normalize((ro.x, ro.y, ro.z, ro.w))
        return pos, q

    def capture_grasp_transform(self):
        """Freeze parcel pose relative to tool0 at the completed PICK pose."""
        tool = self.tool_pose_world()
        if tool is None:
            return False

        tool_pos, tool_q = tool
        parcel_pos = (PICK_XY[0], PICK_XY[1], Z_BELT)
        delta_world = (
            parcel_pos[0] - tool_pos[0],
            parcel_pos[1] - tool_pos[1],
            parcel_pos[2] - tool_pos[2],
        )

        inv_tool_q = _q_conjugate(tool_q)
        self.grasp_offset_tool = _q_rotate(inv_tool_q, delta_world)

        # Parcel is upright on the conveyor when grasped.  Store its initial
        # orientation relative to the tool so it remains rigidly attached if
        # the wrist orientation changes during the path.
        parcel_q_world = (0.0, 0.0, 0.0, 1.0)
        self.orientation_offset = _q_multiply(inv_tool_q, parcel_q_world)

        self.get_logger().info(
            f"Attached {self.grasp_part} to tool0 | "
            f"offset=({self.grasp_offset_tool[0]:.3f}, "
            f"{self.grasp_offset_tool[1]:.3f}, "
            f"{self.grasp_offset_tool[2]:.3f})")
        return True

    def publish_vacuum_state(self):
        # Heartbeat ensures a late-joining robot node can discover the state.
        self.vacuum_attached_pub.publish(Bool(data=self.vacuum_attached))

    def on_vacuum_enable(self, msg):
        enabled = bool(msg.data)
        if enabled != self.vacuum_enabled:
            self.vacuum_enabled = enabled
            self.get_logger().info(f"Vacuum {'ON' if enabled else 'OFF'}")
            if not enabled and self.vacuum_attached:
                self.begin_release()
        if enabled and not self.vacuum_attached and not self.release_pending:
            self.maybe_attach()

    def maybe_attach(self):
        if not self.vacuum_enabled or self.vacuum_attached:
            return
        # Commands are accepted only at PICK, which remains current until
        # the robot confirms vacuum attachment and starts its LIFT move.
        if self.last_status != "PICK":
            return
        tool = self.tool_pose_world()
        if tool is None:
            return
        tool_pos, tool_q = tool
        offset = float(self.get_parameter("cup_offset_z").value)
        cup_delta = _q_rotate(tool_q, (0.0, 0.0, offset))
        cup_pos = tuple(a + b for a, b in zip(tool_pos, cup_delta))
        dx = cup_pos[0] - PICK_XY[0]
        dy = cup_pos[1] - PICK_XY[1]
        dz = cup_pos[2] - Z_BELT
        xy_tol = float(self.get_parameter("vacuum_xy_tolerance").value)
        z_tol = float(self.get_parameter("vacuum_z_tolerance").value)
        if math.hypot(dx, dy) > xy_tol or abs(dz) > z_tol:
            now = time.monotonic()
            if now - self.last_grasp_warning > 1.0:
                self.last_grasp_warning = now
                self.get_logger().warn(
                    f"Vacuum did not seal: cup vs nominal parcel "
                    f"dx={dx:+.3f}, dy={dy:+.3f}, dz={dz:+.3f} m "
                    f"(tol XY={xy_tol:.3f}, Z={z_tol:.3f})")
            return
        self.grasp_part = self.active_part
        if not self.capture_grasp_transform():
            return
        self.vacuum_attached = True
        self.holding = True
        self.publish_vacuum_state()

    def begin_release(self):
        # Keep the parcel name frozen until the Gazebo release is confirmed.
        x, y, z = self.slot_for_cycle()
        self.holding = False
        self.release_pending = True
        self.release_target = (x, y, z, (0.0, 0.0, 0.0, 1.0))
        self.queue_pose(x, y, z, self.release_target[3], part=self.grasp_part)
        self.get_logger().info(
            f"Releasing {self.grasp_part} toward {self.cycle_dest} slot "
            f"({x:.2f}, {y:.2f}, {z:.2f})")

    def on_status(self, msg):
        s = msg.data
        if s == self.last_status:
            return
        self.last_status = s
        if s == "PICK":
            self.cycle_dest = self.destination
            self.get_logger().info(
                f"Pick started: {self.active_part} -> {self.cycle_dest}")
        elif s == "LIFT":
            self.get_logger().info(f"Lifting {self.grasp_part}")
        elif s == "PLACE_AT":
            self.get_logger().info(
                f"Carrying {self.grasp_part} to {self.cycle_dest}")

    def update(self):
        if self.vacuum_enabled and not self.vacuum_attached:
            self.maybe_attach()
        if self.holding:
            tool = self.tool_pose_world()
            if tool is not None:
                tool_pos, tool_q = tool
                offset_world = _q_rotate(tool_q, self.grasp_offset_tool)
                parcel_pos = (
                    tool_pos[0] + offset_world[0],
                    tool_pos[1] + offset_world[1],
                    tool_pos[2] + offset_world[2],
                )
                parcel_q = _q_normalize(
                    _q_multiply(tool_q, self.orientation_offset))
                self.queue_pose(*parcel_pos, parcel_q, part=self.grasp_part)
        self.pump_pose_request()

    def queue_pose(self, x, y, z, q, part=None):
        """Keep only newest desired pose, preserving carried parcel identity."""
        entity_name = part if part is not None else self.active_part
        self.queued_pose = (
            entity_name, float(x), float(y), float(z), tuple(q))

    def pump_pose_request(self):
        if self.pose_request_in_flight or self.queued_pose is None:
            return
        if not self.cli.service_is_ready():
            return

        entity_name, x, y, z, q = self.queued_pose
        self.queued_pose = None

        req = SetEntityPose.Request()
        req.entity = Entity()
        req.entity.name = entity_name
        req.entity.type = Entity.MODEL

        p = Pose()
        p.position.x = x
        p.position.y = y
        p.position.z = z
        p.orientation.x = q[0]
        p.orientation.y = q[1]
        p.orientation.z = q[2]
        p.orientation.w = q[3]
        req.pose = p

        self.current_pose_is_release = (
            self.release_pending and entity_name == self.grasp_part
            and self.release_target is not None
            and (x, y, z, q) == self.release_target)
        self.pose_request_in_flight = True
        future = self.cli.call_async(req)
        future.add_done_callback(self.pose_response)

    def pose_response(self, future):
        self.pose_request_in_flight = False
        was_release = self.current_pose_is_release
        self.current_pose_is_release = False
        try:
            result = future.result()
            if not result.success:
                self.get_logger().warn("Gazebo rejected parcel pose update")
                if was_release and self.release_pending:
                    self.queue_pose(*self.release_target, part=self.grasp_part)
                return
            if was_release and self.release_pending:
                self.release_pending = False
                self.release_target = None
                self.vacuum_attached = False
                self.counts[self.cycle_dest] += 1
                self.publish_vacuum_state()
                self.get_logger().info(
                    f"Released {self.grasp_part} onto {self.cycle_dest} | "
                    f"A={self.counts['A']} B={self.counts['B']} "
                    f"C={self.counts['C']} R={self.counts['REJECT']}")
        except Exception as exc:
            self.get_logger().error(f"SetEntityPose failed: {exc}")
            if was_release and self.release_pending:
                self.queue_pose(*self.release_target, part=self.grasp_part)


def main(args=None):
    rclpy.init(args=args)
    node = GraspManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
