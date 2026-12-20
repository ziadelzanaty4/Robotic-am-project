#!/usr/bin/env python3
"""Plans the pen pick-up / RAMZGH writing / pen return with the 5-joint IK and executes it through the SAME
ros2_control controllers MoveIt uses (/arm_controller and /gripper_controller). Shows paper, pen holder and the
planned letters in RViz on /pen_path."""
import os, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.action import ActionClient
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from visualization_msgs.msg import Marker, MarkerArray
from ament_index_python.packages import get_package_share_directory
from . import config as C
from .planner import Planner


class Writer(Node):
    def __init__(self):
        super().__init__("myarm_writer")
        self.declare_parameter("execute", True)
        self.declare_parameter("start_delay", 8.0)
        self.declare_parameter("grip_wait", 1.5)
        urdf = os.path.join(get_package_share_directory("myarm_writer"), "config", "myarm.urdf")
        self.plan = Planner(urdf)
        self.cmds = self.plan.build()
        self.get_logger().info(f"write_node v4: planned {len(self.cmds)} commands, worst IK error {self.plan.worst_err*1000:.2f} mm")
        self.arm_ac = ActionClient(self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
        self.grip_ac = ActionClient(self, FollowJointTrajectory, "/gripper_controller/follow_joint_trajectory")
        self.pub = self.create_publisher(MarkerArray, "/pen_path", 1)
        self.markers = self._make_markers()
        self.create_timer(1.0, lambda: self.pub.publish(self.markers))

    # ------------------------------------------------------------------ RViz markers
    def _make_markers(self):
        arr = MarkerArray()
        def base(i, typ):
            m = Marker(); m.header.frame_id = "world"; m.ns = "writer"; m.id = i; m.type = typ; m.action = Marker.ADD
            m.pose.orientation.w = 1.0; return m
        # paper
        ox, oy = C.PAPER_ORIGIN
        n = len(C.TEXT)
        w = n * C.LETTER_W + (n - 1) * C.LETTER_GAP
        m = base(0, Marker.CUBE)
        m.pose.position.x = ox + C.LETTER_H / 2; m.pose.position.y = oy + w / 2; m.pose.position.z = C.PAPER_Z - 0.0005
        m.scale.x = C.LETTER_H + 0.04; m.scale.y = w + 0.04; m.scale.z = 0.001
        m.color.r = m.color.g = m.color.b = 0.95; m.color.a = 1.0; arr.markers.append(m)
        # pen holder / pen
        px, py = C.PEN_STAND_XY
        m = base(1, Marker.CYLINDER)
        m.pose.position.x = px; m.pose.position.y = py; m.pose.position.z = C.PEN_GRASP_Z + 0.02
        m.scale.x = m.scale.y = 0.008; m.scale.z = 0.12
        m.color.r = 0.1; m.color.g = 0.3; m.color.b = 0.9; m.color.a = 1.0; arr.markers.append(m)
        # planned letters (strokes = consecutive "pen down"/"writing" points)
        sid, cur = 10, None
        for note, p in self.plan.trace:
            if note.endswith("pen down"):
                cur = base(sid, Marker.LINE_STRIP); sid += 1
                cur.scale.x = 0.0015; cur.color.r = 1.0; cur.color.a = 1.0; cur.pose.position.z = 0.0003
                arr.markers.append(cur)
            if cur is not None and (note.endswith("pen down") or note.endswith("writing")):
                from geometry_msgs.msg import Point
                cur.points.append(Point(x=float(p[0]), y=float(p[1]), z=float(p[2])))
            elif cur is not None and note.endswith("pen up"):
                cur = None
        return arr

    # ------------------------------------------------------------------ execution helpers
    def _spin_for(self, sec):
        t0 = time.time()
        while time.time() - t0 < sec:
            rclpy.spin_once(self, timeout_sec=0.05)

    def _send(self, client, joints, pts):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(joints)
        for t, q in pts:
            p = JointTrajectoryPoint()
            p.positions = [float(x) for x in q]
            p.time_from_start = Duration(sec=int(t), nanosec=int((t % 1.0) * 1e9))
            goal.trajectory.points.append(p)
        fut = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut)
        gh = fut.result()
        if gh is None or not gh.accepted:
            raise RuntimeError("trajectory goal rejected by the controller")
        rf = gh.get_result_async()
        rclpy.spin_until_future_complete(self, rf)
        res = rf.result()
        if res.result.error_code != 0:
            self.get_logger().warn(f"controller error_code={res.result.error_code}: {res.result.error_string}")

    def run(self):
        d = float(self.get_parameter("start_delay").value)
        self.get_logger().info(f"starting in {d:.0f} s - hand on the servo power switch!")
        self._spin_for(d)
        self.get_logger().info("waiting for controllers...")
        self.arm_ac.wait_for_server(); self.grip_ac.wait_for_server()
        last = np.zeros(5); seg = []; t = 0.0

        def flush():
            nonlocal seg, t
            if seg: self._send(self.arm_ac, C.ARM_JOINTS, seg)
            seg = []; t = 0.0

        for i, (kind, data, note) in enumerate(self.cmds):
            if kind in ("home", "move"):
                q = np.zeros(5) if kind == "home" else self.plan.qmap[i]
                speed = C.WRITE_SPEED if ("writing" in note or "pen down" in note) else C.TRAVEL_SPEED
                t += max(float(np.max(np.abs(q - last))) / speed, 0.03)
                seg.append((t, q)); last = q
            elif kind == "grip":
                flush()
                target = C.GRIP_OPEN_RAD if note == "open" else C.GRIP_CLOSE_RAD
                self.get_logger().info(f"gripper {note}")
                self._send(self.grip_ac, [C.GRIPPER_JOINT], [(1.0, [target])])
            elif kind == "wait":
                flush(); self._spin_for(max(float(data), float(self.get_parameter("grip_wait").value)))
        flush()
        self.get_logger().info("Done: RAMZGH written.")


def main():
    rclpy.init()
    node = Writer()
    try:
        if node.get_parameter("execute").value:
            node.run()
        rclpy.spin(node)          # keep markers alive for RViz
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
