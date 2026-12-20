"""joint angles (rad) -> servo angles (deg). No ROS here, so it can be tested anywhere."""
import math

JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5"]
SERVO_OF = [6, 5, 4, 3, 2]          # joint1 = base = servo 6 ... joint5 = servo 2.  Gripper = servo 1.
GRIP_JOINT = "joint_gear1"


class ServoMap:
    def __init__(self, zero_deg, sign, servo_min, servo_max,
                 grip_open_rad, grip_close_rad, grip_open_deg, grip_close_deg):
        self.zero, self.sign = list(zero_deg), list(sign)
        self.lo, self.hi = list(servo_min), list(servo_max)       # index 0..5 = servo 1..6
        self.gor, self.gcr, self.god, self.gcd = grip_open_rad, grip_close_rad, grip_open_deg, grip_close_deg

    def ready(self, q):
        return all(j in q for j in JOINTS + [GRIP_JOINT])

    def angles(self, q):
        """q: dict joint name -> rad.  returns list of 6 servo angles, index 0 = servo 1."""
        d = [0.0] * 6
        for k, (j, s) in enumerate(zip(JOINTS, SERVO_OF)):
            d[s - 1] = self.zero[k] + self.sign[k] * math.degrees(q[j])
        f = (q[GRIP_JOINT] - self.gor) / (self.gcr - self.gor)
        d[0] = self.god + max(0.0, min(1.0, f)) * (self.gcd - self.god)
        return [max(self.lo[i], min(self.hi[i], d[i])) for i in range(6)]
