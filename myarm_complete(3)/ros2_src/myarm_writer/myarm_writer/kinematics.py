"""Forward / inverse kinematics read straight from your URDF (5 revolute joints + gripper)."""
import numpy as np, xml.etree.ElementTree as ET
from . import config as C

def _rot(axis, q):
    a = np.asarray(axis, float); a = a / np.linalg.norm(a)
    K = np.array([[0,-a[2],a[1]],[a[2],0,-a[0]],[-a[1],a[0],0]])
    return np.eye(3) + np.sin(q)*K + (1-np.cos(q))*(K@K)

class Arm:
    def __init__(self, urdf):
        root = ET.parse(urdf).getroot()
        joints = {j.get("name"): j for j in root.findall("joint")}
        self.o, self.ax, self.lo, self.hi = [], [], [], []
        for n in C.ARM_JOINTS:
            j = joints[n]
            self.o.append(np.array(j.find("origin").get("xyz").split(), float))
            self.ax.append(np.array(j.find("axis").get("xyz").split(), float))
            lim = j.find("limit")
            self.lo.append(float(lim.get("lower"))); self.hi.append(float(lim.get("upper")))
        self.lo, self.hi = np.array(self.lo), np.array(self.hi)
        self.grasp = np.array(C.GRASP_POINT_LOCAL); self.tip = np.array(C.PEN_TIP_LOCAL)
        self.pen_axis_local = self.tip - self.grasp
        self.pen_axis_local /= np.linalg.norm(self.pen_axis_local)
        self.w = C.ORIENT_WEIGHT   # orientation weight (writer lowers it for free-space travel)

    def fk(self, q):
        """returns (R, p) of gripperbase in the base frame"""
        R, p = np.eye(3), np.zeros(3)
        for o, ax, qi in zip(self.o, self.ax, q):
            p = p + R @ o
            R = R @ _rot(ax, qi)
        return R, p

    def point(self, q, local):
        R, p = self.fk(q); return p + R @ np.asarray(local)

    def pen_axis_world(self, q):
        R, _ = self.fk(q); return R @ self.pen_axis_local

    def _res(self, q, target, local):
        R, p = self.fk(q)
        e_pos = target - (p + R @ local)
        e_or = (R @ self.pen_axis_local) - np.array(C.PEN_AXIS_WORLD)
        return np.concatenate([e_pos, self.w * e_or]), e_pos, e_or

    def ik(self, target, local, q0, iters=200, tol=2e-4):
        """damped least squares; position + 'pen points down' (5 equations for 5 joints)."""
        q = np.clip(np.array(q0, float), self.lo, self.hi)
        local = np.asarray(local, float); target = np.asarray(target, float)
        lam = 1e-3
        for _ in range(iters):
            r, e_pos, _ = self._res(q, target, local)
            if np.linalg.norm(e_pos) < tol and np.linalg.norm(r[3:]) < 5e-3 + 1e-9:
                break
            J = np.zeros((6, 5)); h = 1e-6
            for k in range(5):
                dq = q.copy(); dq[k] += h
                J[:, k] = (self._res(dq, target, local)[0] - r) / h
            # r = target - current  ->  J = d r / dq ;  step = -(J^T J + lam I)^-1 J^T r
            dq = -np.linalg.solve(J.T @ J + lam*np.eye(5), J.T @ r)
            dq = np.clip(dq, -0.2, 0.2)
            q = np.clip(q + dq, self.lo, self.hi)
        r, e_pos, e_or = self._res(q, target, local)
        return q, float(np.linalg.norm(e_pos)), float(np.linalg.norm(e_or))

def q_to_servo(q):
    """joint radians (5) -> servo degrees dict {servo_no: deg}"""
    out = {}
    for i, s in enumerate(C.JOINT_TO_SERVO):
        out[s] = float(np.clip(C.ZERO_DEG[i] + C.SIGN[i]*np.degrees(q[i]), 0, 180))
    return out
