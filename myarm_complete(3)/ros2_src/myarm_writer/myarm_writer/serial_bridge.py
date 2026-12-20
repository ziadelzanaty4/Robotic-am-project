#!/usr/bin/env python3
"""Mirrors /joint_states onto the REAL arm through the Arduino (arm_driver.ino). Parameters: config/servo_calibration.yaml"""
import time
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import JointState
from .servo_map import ServoMap


class Bridge(Node):
    def __init__(self):
        super().__init__("serial_bridge")
        P = self.declare_parameter
        P("port", "/dev/ttyACM0"); P("baud", 115200); P("dry", False)
        P("rate_hz", 30.0); P("first_move_speed", 25.0); P("speed", 120.0)
        P("zero_deg", [90.0, 90.0, 0.0, 90.0, 90.0]); P("sign", [1.0, 1.0, 1.0, 1.0, 1.0])
        P("servo_min", [0.0] * 6); P("servo_max", [180.0] * 6)
        P("grip_open_rad", -0.2); P("grip_close_rad", 0.6); P("grip_open_deg", 120.0); P("grip_close_deg", 60.0)
        g = lambda n: self.get_parameter(n).value
        self.map = ServoMap(g("zero_deg"), g("sign"), g("servo_min"), g("servo_max"),
                            g("grip_open_rad"), g("grip_close_rad"), g("grip_open_deg"), g("grip_close_deg"))
        self.dry, self.q, self.last, self.t_first, self.warned = g("dry"), {}, None, None, False
        self.v_first, self.v = g("first_move_speed"), g("speed")
        self.ser = None
        if not self.dry:
            self._open(g("port"), g("baud"))
        self.create_subscription(JointState, "/joint_states", self._cb, 10)
        self.create_timer(1.0 / g("rate_hz"), self._tick)
        self.get_logger().info("serial_bridge v4 (streaming S commands) ready" + (" (DRY RUN - nothing is sent)" if self.dry else ""))

    def _open(self, port, baud):
        import serial
        self.ser = serial.Serial(port, baud, timeout=2.0)
        self.get_logger().info(f"opened {port}, waiting for the Arduino to boot (about 5 s)...")
        t0, banner = time.time(), None
        while time.time() - t0 < 12:
            line = self.ser.readline().decode(errors="ignore").strip()
            if line in ("READY", "NO_PCA9685"):
                banner = line; break
        if banner == "NO_PCA9685":
            raise RuntimeError("Arduino cannot see the PCA9685 servo board: check SDA->A4, SCL->A5, VCC, GND.")
        self.ser.reset_input_buffer()
        self.ser.write(b"PING\n")
        if self.ser.readline().decode(errors="ignore").strip() != "PONG":
            raise RuntimeError("Arduino does not answer. Upload arduino/arm_driver/arm_driver.ino, close the "
                               "Serial Monitor, and make sure no other program uses the port.")
        self.get_logger().info("Arduino answered PING - connection OK")

    def _cb(self, msg):
        for n, p in zip(msg.name, msg.position):
            self.q[n] = p

    def _drain(self):
        """read (without waiting) anything the Arduino sent back; errors mean an old sketch"""
        while self.ser.in_waiting:
            line = self.ser.readline().decode(errors="ignore").strip()
            if line.startswith("ERR") and not self.warned:
                self.warned = True
                self.get_logger().error(f"Arduino says '{line}' - upload the NEWEST arduino/arm_driver/arm_driver.ino (v4)")

    def _tick(self):
        if not self.map.ready(self.q):
            return
        d = self.map.angles(self.q)
        if self.last and all(abs(a - b) < 0.2 for a, b in zip(d, self.last)):
            return
        now = time.time()
        if self.t_first is None:
            self.t_first = now
        speed = self.v_first if now - self.t_first < 4.0 else self.v     # slow only for the very first move
        line = "S " + " ".join(f"{a:.1f}" for a in d) + f" {speed:.0f}"
        if self.dry:
            self.get_logger().info(line)
        else:
            self.ser.write((line + "\n").encode())      # streaming command: no waiting for a reply
            self._drain()
        self.last = d


def main():
    rclpy.init()
    node = Bridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
