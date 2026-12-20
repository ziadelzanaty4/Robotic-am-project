#!/usr/bin/env python3
"""Differential-drive controller: /cmd_vel -> /joint_states (+ PWM over USB serial)."""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState

try:
    import serial
except ImportError:  # pyserial missing -> simulation only
    serial = None


class DifferentialDriveController(Node):
    def __init__(self):
        super().__init__('differential_drive_controller')

        # ---- parameters ----
        self.declare_parameter('wheel_radius', 0.03)
        self.declare_parameter('wheel_separation', 0.14)
        self.declare_parameter('left_joint_name', 'left_wheel_joint')
        self.declare_parameter('right_joint_name', 'right_wheel_joint')
        self.declare_parameter('serial_port', '/dev/ttyACM0')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('max_wheel_speed', 20.0)   # rad/s that maps to PWM 255
        self.declare_parameter('cmd_timeout', 0.5)        # s without /cmd_vel -> stop

        self.r = self.get_parameter('wheel_radius').value
        self.L = self.get_parameter('wheel_separation').value
        self.left_name = self.get_parameter('left_joint_name').value
        self.right_name = self.get_parameter('right_joint_name').value
        self.max_w = self.get_parameter('max_wheel_speed').value
        self.cmd_timeout = self.get_parameter('cmd_timeout').value

        # ---- state ----
        self.v = 0.0
        self.w = 0.0
        self.w_left = 0.0
        self.w_right = 0.0
        self.theta_left = 0.0
        self.theta_right = 0.0
        self.last_time = self.get_clock().now()
        self.last_cmd_time = self.get_clock().now()
        self.last_sent = None

        # ---- serial ----
        self.ser = None
        port = self.get_parameter('serial_port').value
        baud = self.get_parameter('baud_rate').value
        if serial is None:
            self.get_logger().warn('pyserial not installed: running in simulation only')
        else:
            try:
                self.ser = serial.Serial(port, baud, timeout=0.1)
                self.get_logger().info(f'Connected to Arduino on {port}')
            except Exception as e:  # noqa
                self.get_logger().warn(f'Could not open {port} ({e}): simulation only')

        # ---- ROS interfaces ----
        self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_cb, 10)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.create_timer(0.02, self.update)      # 50 Hz joint state + integration
        self.create_timer(0.05, self.send_serial)  # 20 Hz serial commands
        self.create_timer(0.1, self.read_serial)   # print Arduino replies
        self.get_logger().info('Differential drive controller started.')

    # inverse kinematics
    def cmd_vel_cb(self, msg: Twist):
        v = msg.linear.x
        w = msg.angular.z
        self.w_left = (v - w * self.L / 2.0) / self.r
        self.w_right = (v + w * self.L / 2.0) / self.r
        self.last_cmd_time = self.get_clock().now()

    def update(self):
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds * 1e-9
        self.last_time = now

        # safety: stop if commands stop arriving
        if (now - self.last_cmd_time).nanoseconds * 1e-9 > self.cmd_timeout:
            self.w_left = 0.0
            self.w_right = 0.0

        # theta_new = theta_old + omega * dt (left and right separately)
        self.theta_left += self.w_left * dt
        self.theta_right += self.w_right * dt

        js = JointState()
        js.header.stamp = now.to_msg()
        js.name = [self.left_name, self.right_name]
        js.position = [self.theta_left, self.theta_right]
        js.velocity = [self.w_left, self.w_right]
        self.joint_pub.publish(js)

    def to_pwm(self, w):
        pwm = int(round(w / self.max_w * 255.0))
        return max(-255, min(255, pwm))

    def send_serial(self):
        left = self.to_pwm(self.w_left)
        right = self.to_pwm(self.w_right)
        if self.ser is None:
            return
        try:
            self.ser.write(f'{left},{right}\n'.encode())
            self.last_sent = (left, right)
        except Exception as e:  # noqa
            self.get_logger().error(f'Serial write failed: {e}')

    def read_serial(self):
        if self.ser is None:
            return
        try:
            while self.ser.in_waiting:
                line = self.ser.readline().decode(errors='ignore').strip()
                if line:
                    self.get_logger().info(f'Arduino: {line}')
        except Exception as e:  # noqa
            self.get_logger().error(f'Serial read failed: {e}')

    def destroy_node(self):
        if self.ser is not None:
            try:
                self.ser.write(b'0,0\n')   # stop motors on shutdown
                self.ser.close()
            except Exception:  # noqa
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = DifferentialDriveController()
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
