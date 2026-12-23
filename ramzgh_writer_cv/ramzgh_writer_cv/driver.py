"""Replaces ros2_control on the real arm: trajectory action servers -> serial -> Arduino."""
import math
import threading
import time
import numpy as np
import rclpy
import serial
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from control_msgs.action import FollowJointTrajectory
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Trigger


class Driver(Node):
    def __init__(self):
        super().__init__('servo_driver', automatically_declare_parameters_from_overrides=True)
        self.lock = threading.Lock()
        self.ser, self.enabled, self.busy = None, False, False
        self.deg = list(self.p('home_deg'))
        group = ReentrantCallbackGroup()
        self.pub = self.create_publisher(JointState, '/joint_states', 10)
        self.create_timer(0.05, self.publish, callback_group=group)
        self.create_subscription(Float64MultiArray, '/servo/jog', self.jog, 10, callback_group=group)
        self.create_service(Trigger, '/servo/enable', self.enable, callback_group=group)
        self.create_service(Trigger, '/servo/disable', self.disable, callback_group=group)
        arm = dict(zip(self.p('arm_joints'), self.p('arm_servo_index')))
        grip = {self.p('gripper_joint'): self.p('gripper_servo_index')}
        self.servers_ = [ActionServer(
            self, FollowJointTrajectory, f'/{n}/follow_joint_trajectory', callback_group=group,
            execute_callback=lambda g, m=m: self.run(g, m), goal_callback=self.accept,
            cancel_callback=lambda _: CancelResponse.ACCEPT)
            for n, m in (('arm_controller', arm), ('gripper_controller', grip))]

    def p(self, name):
        return self.get_parameter(name).value

    def connect(self):
        if self.ser is None:
            self.ser = serial.Serial(self.p('port'), self.p('baud'), timeout=2.5, write_timeout=0.5)
            time.sleep(2.2)  # the Uno resets when the port opens
            self.ser.reset_input_buffer()

    def send(self, text):
        checksum = 0
        for b in text.encode():
            checksum ^= b
        with self.lock:
            try:
                self.connect()
                self.ser.write(f'{text}*{checksum:02X}\n'.encode())
                reply = self.ser.readline().decode(errors='replace').strip()
            except (serial.SerialException, OSError) as e:
                if self.ser:
                    self.ser.close()
                self.ser, self.enabled = None, False
                raise RuntimeError(f'Serial failure on {self.p("port")}: {e}')
        if not reply.startswith('OK'):
            self.enabled = False
            raise RuntimeError(f'Arduino replied "{reply or "nothing (timeout)"}" to "{text}"')
        return reply

    def move(self, deg):
        self.send('M ' + ' '.join(str(int(round(d * 10))) for d in deg))
        self.deg = list(deg)

    def enable(self, _, res):
        try:
            self.send('E')
            self.deg, self.enabled = list(self.p('home_deg')), True
            res.success, res.message = True, 'Enabled at home'
        except RuntimeError as e:
            res.success, res.message = False, str(e)
        return res

    def disable(self, _, res):
        self.enabled = False
        try:
            self.send('D')
            res.success, res.message = True, 'PWM off (arm may drop)'
        except RuntimeError as e:
            res.success, res.message = False, str(e)
        return res

    def jog(self, msg):
        """data = [servo index 0..5, degrees]. One joint, small steps."""
        try:
            i, d = int(msg.data[0]), float(msg.data[1])
            if not 0 <= i <= 5 or not math.isfinite(d) or self.busy:
                raise ValueError('bad index/angle, or a trajectory is running')
            self.send(f'J {i} {int(round(d * 10))}')
            self.deg[i] = d
            self.get_logger().info(f'Servo index {i} -> {d} deg')
        except (RuntimeError, ValueError, IndexError) as e:
            self.get_logger().error(str(e))

    def publish(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(self.p('arm_joints')) + [self.p('gripper_joint')]
        idx = list(self.p('arm_servo_index')) + [self.p('gripper_servo_index')]
        msg.position = [math.radians(self.deg[i]) for i in idx]  # commanded, not measured
        self.pub.publish(msg)

    def accept(self, _):
        if not self.enabled:
            self.get_logger().warn('Goal rejected: call /servo/enable first')
            return GoalResponse.REJECT
        if self.busy:
            self.get_logger().warn('Goal rejected: driver is busy with another trajectory')
            return GoalResponse.REJECT
        if not self.p('mapping_verified'):
            self.get_logger().warn('Goal rejected: set mapping_verified: true in robot.yaml after joint checks')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def run(self, handle, mapping):
        result = FollowJointTrajectory.Result()
        traj = handle.request.trajectory
        self.busy = True
        try:
            if not traj.points or any(n not in mapping for n in traj.joint_names):
                raise RuntimeError('Empty trajectory or unknown joint name')
            idx = [mapping[n] for n in traj.joint_names]
            times = [0.0] + [q.time_from_start.sec + q.time_from_start.nanosec * 1e-9 for q in traj.points]
            table = np.array([[math.radians(self.deg[i]) for i in idx]] + [list(q.positions) for q in traj.points])
            last_sent = list(self.deg)
            start = time.monotonic()
            while True:
                t = time.monotonic() - start
                if handle.is_cancel_requested:
                    self.send('S')
                    handle.canceled()
                    return result
                q = [np.interp(t, times, table[:, k]) for k in range(len(idx))]
                deg = list(self.deg)
                for i, v in zip(idx, q):
                    deg[i] = math.degrees(v)
                done = t >= times[-1]
                if done or any(abs(a - b) >= 0.05 for a, b in zip(deg, last_sent)):
                    self.move(deg)
                    last_sent = list(deg)
                if done:
                    break
                time.sleep(1.0 / self.p('rate_hz'))
            time.sleep(0.05)
            handle.succeed()
        except RuntimeError as e:
            self.get_logger().error(str(e))
            result.error_code, result.error_string = -4, str(e)
            handle.abort()
        finally:
            self.busy = False
        return result


def main():
    rclpy.init()
    node = Driver()
    try:
        rclpy.spin(node, executor=MultiThreadedExecutor())
    except KeyboardInterrupt:
        pass
    finally:
        if node.ser:
            node.ser.close()
        node.destroy_node()
        rclpy.try_shutdown()
