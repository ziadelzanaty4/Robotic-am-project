"""Plan pen paths using MoveIt IK/FK/collision services and execute on arm_controller."""
import math
import sys
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Point, Pose, PoseStamped
from moveit_msgs.msg import CollisionObject, MoveItErrorCodes, PlanningScene, RobotState
from moveit_msgs.srv import (
    ApplyPlanningScene,
    GetPositionFK,
    GetPositionIK,
    GetStateValidity,
)
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from trajectory_msgs.msg import JointTrajectoryPoint
from visualization_msgs.msg import Marker
from .geometry import strokes


def _quat_to_down_tilt_deg(q):
    """Angle (deg) between the link's -Z axis and world -Z (0 = vertical pen)."""
    # Z-column of rotation matrix R(q): R @ [0, 0, 1]
    z_x = 2.0 * (q.x * q.z + q.w * q.y)
    z_y = 2.0 * (q.y * q.z - q.w * q.x)
    z_z = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
    # Link -Z dot world -Z == z_z
    _ = (z_x, z_y)
    return math.degrees(math.acos(max(-1.0, min(1.0, z_z))))


class Writer(Node):
    def __init__(self):
        super().__init__('writer', automatically_declare_parameters_from_overrides=True)
        defaults = (
            ('text', 'RAMZGH'),
            ('execute', False),
            ('check_collisions', True),
            ('planning_group', 'arm'),
            ('base_frame', 'base_link'),
            ('tip_link', 'pen_tip'),
            ('pos_tol', 0.002),
            ('max_joint_jump', 0.35),
            ('ik_timeout', 0.05),
            ('ik_yaw_offset_deg', 45.0),
            ('align_yaw_to_target', True),
            ('corner_pause', 0.15),
            ('pen_settle', 0.20),
        )
        for name, default in defaults:
            if not self.has_parameter(name):
                self.declare_parameter(name, default)

        self.q = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.marker = self.create_publisher(Marker, '/pen_path', latched)

        # Persistent MoveIt service clients
        self.ik_client = self.create_client(GetPositionIK, '/compute_ik')
        self.fk_client = self.create_client(GetPositionFK, '/compute_fk')
        self.scene_client = self.create_client(ApplyPlanningScene, '/apply_planning_scene')
        self.valid_client = self.create_client(GetStateValidity, '/check_state_validity')

    def p(self, name):
        return self.get_parameter(name).value

    def on_joints(self, msg):
        d = dict(zip(msg.name, msg.position))
        if all(n in d for n in self.p('arm_joints')):
            self.q = np.array([d[n] for n in self.p('arm_joints')], dtype=float)

    def wait_for_services(self):
        clients = [
            (self.ik_client, '/compute_ik'),
            (self.fk_client, '/compute_fk'),
            (self.scene_client, '/apply_planning_scene'),
            (self.valid_client, '/check_state_validity'),
        ]
        for client, name in clients:
            if not client.wait_for_service(timeout_sec=10.0):
                raise RuntimeError(f'{name} not available (is move_group running?)')

    def call(self, client, name, request):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        if not future.done() or future.result() is None:
            raise RuntimeError(f'Service call {name} timed out or failed')
        return future.result()

    def make_state(self, q):
        state = RobotState()
        state.joint_state.name = list(self.p('arm_joints'))
        state.joint_state.position = [float(v) for v in q]
        return state

    def add_table(self):
        size = [float(v) for v in self.p('table_size')]
        obj = CollisionObject(id='table', operation=CollisionObject.ADD)
        obj.header.frame_id = self.p('base_frame')
        pose = Pose()
        # In front of the robot only, so it does not intersect base_link.
        pose.position.x = 0.08 + size[0] / 2.0
        pose.position.y = 0.0
        pose.position.z = self.p('paper_z') - self.p('table_gap') - size[2] / 2.0
        pose.orientation.w = 1.0
        obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=size)]
        obj.primitive_poses = [pose]
        scene = PlanningScene(is_diff=True)
        scene.world.collision_objects = [obj]
        self.call(self.scene_client, '/apply_planning_scene', ApplyPlanningScene.Request(scene=scene))

    def moveit_fk(self, q):
        req = GetPositionFK.Request()
        req.header.frame_id = self.p('base_frame')
        req.fk_link_names = [self.p('tip_link')]
        req.robot_state = self.make_state(q)
        res = self.call(self.fk_client, '/compute_fk', req)
        if res.error_code.val != MoveItErrorCodes.SUCCESS or not res.pose_stamped:
            raise RuntimeError(f'MoveIt FK failed (code={res.error_code.val})')
        return res.pose_stamped[0].pose

    def moveit_ik(self, target, seed, timeout=None):
        """Solve IK using MoveIt /compute_ik and verify position & tilt via /compute_fk."""
        req = GetPositionIK.Request()
        ik = req.ik_request
        ik.group_name = self.p('planning_group')
        ik.ik_link_name = self.p('tip_link')
        ik.robot_state = self.make_state(seed)
        ik.avoid_collisions = bool(self.p('check_collisions'))
        t = float(self.p('ik_timeout') if timeout is None else timeout)
        ik.timeout = Duration(sec=int(t), nanosec=int((t % 1.0) * 1e9))

        ps = PoseStamped()
        ps.header.frame_id = self.p('base_frame')
        ps.pose.position.x = float(target[0])
        ps.pose.position.y = float(target[1])
        ps.pose.position.z = float(target[2])
        if self.p('align_yaw_to_target'):
            # Align tool yaw with the arm plane azimuth so a 5-DOF arm can keep roll=pitch=0.
            yaw = math.atan2(target[1], target[0]) - math.radians(self.p('ik_yaw_offset_deg'))
            ps.pose.orientation.z = math.sin(yaw / 2.0)
            ps.pose.orientation.w = math.cos(yaw / 2.0)
        else:
            ps.pose.orientation.w = 1.0
        ik.pose_stamped = ps

        res = self.call(self.ik_client, '/compute_ik', req)
        if res.error_code.val != MoveItErrorCodes.SUCCESS:
            return None, None, f'code={res.error_code.val}'

        sol = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
        joints = list(self.p('arm_joints'))
        if not all(n in sol for n in joints):
            return None, None, 'missing joint in IK solution'
        q = np.array([sol[n] for n in joints], dtype=float)

        pose = self.moveit_fk(q)
        actual = np.array([pose.position.x, pose.position.y, pose.position.z])
        err = float(np.linalg.norm(actual - target))
        if err > self.p('pos_tol'):
            return None, None, f'pos error {err * 1000:.1f} mm > tol'
        tilt = _quat_to_down_tilt_deg(pose.orientation)
        return q, tilt, None

    def check(self, q, tilt, target, err_msg=None):
        if q is None:
            detail = f' ({err_msg})' if err_msg else ''
            raise RuntimeError(f'UNREACHABLE pen point {target.round(3)}{detail}. Nothing was sent.')
        if tilt > self.p('max_tilt_deg'):
            raise RuntimeError(
                f'Pen tilt {tilt:.1f} deg at {target.round(3)} exceeds max_tilt_deg '
                f'({self.p("max_tilt_deg")}).'
            )

    def plan(self):
        self.wait_for_services()
        if self.p('check_collisions'):
            self.add_table()

        yaw = math.radians(self.p('paper_yaw_deg'))
        up, down, step = self.p('pen_up_z'), self.p('pen_down_z'), self.p('step')

        def world(x, y, z):
            c, s = math.cos(yaw), math.sin(yaw)
            return np.array([
                self.p('paper_x') + c * x - s * y,
                self.p('paper_y') + s * x + c * y,
                self.p('paper_z') + z,
            ])

        marker = Marker(type=Marker.LINE_LIST, action=Marker.ADD)
        marker.header.frame_id = self.p('base_frame')
        marker.scale.x = 0.0015
        marker.color.r = marker.color.a = 1.0
        marker.pose.orientation.w = 1.0

        moves, last_letter = [], None  # (xyz, speed, pause_before)
        corner_pause = float(self.p('corner_pause'))
        pen_settle = float(self.p('pen_settle'))
        for letter, pts in strokes(
            self.p('text'),
            self.p('letter_width'),
            self.p('letter_height'),
            self.p('letter_spacing'),
        ):
            pause = self.p('letter_pause') if letter != last_letter else 0.0
            last_letter = letter
            moves.append((world(*pts[0], up), self.p('travel_speed'), pause))
            moves.append((world(*pts[0], down), self.p('write_speed'), 0.0))
            for i, (a, b) in enumerate(zip(pts, pts[1:])):
                seg_pause = pen_settle if i == 0 else corner_pause
                moves.append((world(*b, down), self.p('write_speed'), seg_pause))
                marker.points += [
                    Point(x=float(v[0]), y=float(v[1]), z=float(v[2]))
                    for v in (world(*a, 0.0), world(*b, 0.0))
                ]
            moves.append((world(*pts[-1], up), self.p('write_speed'), corner_pause))
        self.marker.publish(marker)

        traj, t = [], 0.0
        max_tilt_seen = 0.0
        # Seed approach with a neutral pose if current state is at exact zero (avoids singular start)
        q, tilt, err_msg = self.moveit_ik(moves[0][0], self.q, timeout=0.5)
        self.check(q, tilt, moves[0][0], err_msg)
        max_tilt_seen = max(max_tilt_seen, tilt)

        # Approach from current pose (typically all zeros) with fast cosine ramp
        max_delta = float(np.abs(q - self.q).max())
        n = max(10, int(math.ceil(max_delta / 0.04)))
        span = max(max_delta / self.p('max_joint_speed'), 0.8)
        for k in range(1, n + 1):
            s = 0.5 * (1.0 - math.cos(math.pi * k / n))
            t += span / n
            traj.append((self.q + (q - self.q) * s, t))

        pos = moves[0][0]
        for goal, speed, pause in moves[1:]:
            t += pause
            if pause:
                traj.append((q, t))
            dist = float(np.linalg.norm(goal - pos))
            count = max(1, int(math.ceil(dist / step)))
            for k in range(1, count + 1):
                target = pos + (goal - pos) * k / count
                new, tilt, err_msg = self.moveit_ik(target, q)
                self.check(new, tilt, target, err_msg)
                max_tilt_seen = max(max_tilt_seen, tilt)
                jump = float(np.abs(new - q).max())
                if jump > self.p('max_joint_jump'):
                    raise RuntimeError(
                        f'Joint jump {jump:.2f} rad near {target.round(3)} (branch flip/singularity?).'
                    )
                t += max(dist / count / speed, jump / self.p('max_joint_speed'), 0.02)
                q = new
                traj.append((q, t))
            pos = goal

        self.get_logger().info(f'MoveIt IK max pen tilt: {max_tilt_seen:.1f} deg')
        return traj

    def check_collisions(self, traj):
        for q, _ in traj[::3] + traj[-1:]:
            req = GetStateValidity.Request(group_name=self.p('planning_group'))
            req.robot_state = self.make_state(q)
            req.robot_state.is_diff = True
            res = self.call(self.valid_client, '/check_state_validity', req)
            if not res.valid:
                pairs = {(c.contact_body_1, c.contact_body_2) for c in res.contacts}
                raise RuntimeError(f'Collision or invalid state: {pairs}. Nothing was sent.')

    def execute(self, traj):
        client = ActionClient(self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        if not client.wait_for_server(timeout_sec=5.0):
            raise RuntimeError('arm_controller action not available (is the driver running?)')
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(self.p('arm_joints'))
        for q, t in traj:
            goal.trajectory.points.append(
                JointTrajectoryPoint(
                    positions=[float(v) for v in q],
                    time_from_start=Duration(sec=int(t), nanosec=int((t % 1.0) * 1e9)),
                )
            )
        sent = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, sent)
        handle = sent.result()
        if not handle.accepted:
            raise RuntimeError('Goal rejected. Did you call /servo/enable and set mapping_verified: true?')
        done = handle.get_result_async()
        try:
            rclpy.spin_until_future_complete(self, done)
        except KeyboardInterrupt:
            rclpy.spin_until_future_complete(self, handle.cancel_goal_async(), timeout_sec=2.0)
            raise
        if done.result().result.error_code != 0:
            raise RuntimeError(done.result().result.error_string)


def main():
    rclpy.init()
    node = Writer()
    failed = False
    try:
        for _ in range(100):
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.q is not None:
                break
        else:
            raise RuntimeError('No /joint_states received for arm_joints')
        traj = node.plan()
        if node.p('check_collisions'):
            node.check_collisions(traj)
        node.get_logger().info(f'Plan OK: {len(traj)} points, {traj[-1][1]:.1f} s')
        if node.p('execute'):
            start = node.q.copy()
            node.execute(traj)
            back_q = traj[-1][0]
            max_delta = float(np.abs(start - back_q).max())
            span = max(max_delta / node.p('max_joint_speed'), 0.8)
            n_back = max(10, int(math.ceil(max_delta / 0.04)))
            back = [
                (back_q + (start - back_q) * (0.5 * (1.0 - math.cos(math.pi * k / n_back))),
                 span * k / n_back)
                for k in range(1, n_back + 1)
            ]
            if node.p('check_collisions'):
                node.check_collisions(back)
            node.execute(back)
            node.get_logger().info('Finished and returned to start pose')
        else:
            node.get_logger().info('DRY RUN: nothing moved. View /pen_path in RViz.')
            rclpy.spin_once(node, timeout_sec=1.0)
    except (RuntimeError, ValueError) as e:
        failed = True
        node.get_logger().error(str(e))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    if failed:
        sys.exit(1)
