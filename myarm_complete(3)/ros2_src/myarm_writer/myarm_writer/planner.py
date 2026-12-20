"""Builds the whole job (pick pen -> write -> put pen back) as a list of servo commands."""
import numpy as np
from . import config as C
from .kinematics import Arm, q_to_servo
from .letters import text_strokes

class Planner:
    def __init__(self, urdf):
        self.qmap = {}                                           # command index -> joint angles (rad)
        self.arm = Arm(urdf); self.q = np.zeros(5); self.cmds = []   # (kind, {servo:deg}, note)
        self.worst_err = 0.0
        self.trace = []                                          # (note, tip xyz) for the preview plot

    # ---- low level -------------------------------------------------------
    def _solve(self, target, local, tries=60, seed=0):
        rng = np.random.default_rng(seed)
        q, e, eo = self.arm.ik(target, local, self.q)
        k = 0
        bad = lambda e, eo: e > 5e-4 or (self.arm.w > 0 and eo > 0.12)
        while bad(e, eo) and k < tries:      # restart from random poses if stuck
            q2, e2, eo2 = self.arm.ik(target, local, rng.uniform(self.arm.lo, self.arm.hi))
            if e2 + self.arm.w*eo2 < e + self.arm.w*eo: q, e, eo = q2, e2, eo2
            k += 1
        if e > 1.5e-3:
            raise RuntimeError(f"Target {np.round(target,3)} unreachable (error {e*1000:.1f} mm). "
                               f"Move PAPER_ORIGIN / PEN_STAND_XY in config.py closer to the reachable zone.")
        self.worst_err = max(self.worst_err, e)
        return q

    def _emit(self, q, note="", free=False):
        if not free and np.degrees(np.max(np.abs(q - self.q))) > C.MAX_JOINT_STEP_DEG:
            raise RuntimeError(f"IK jump of {np.degrees(np.max(np.abs(q-self.q))):.1f} deg at {note}")
        self.q = q; self.cmds.append(("move", q_to_servo(q), note))
        self.qmap[len(self.cmds) - 1] = q.copy()
        self.trace.append((note, self.arm.point(q, self.arm.tip)))

    def goto(self, target, local, note="", step=C.STEP):
        """straight line from the current tip position to target (cartesian interpolation)"""
        cur = self.arm.point(self.q, local)
        n = max(1, int(np.ceil(np.linalg.norm(np.array(target) - cur) / step)))
        for i in range(1, n + 1):
            p = cur + (np.array(target) - cur) * i / n
            self._emit(self._solve(p, local), note)

    def gripper(self, open_):
        self.cmds.append(("grip", {C.GRIPPER_SERVO: C.GRIPPER_OPEN_DEG if open_ else C.GRIPPER_CLOSE_DEG},
                          "open" if open_ else "close"))

    # ---- the job ----------------------------------------------------------
    def build(self):
        A, g, tip = self.arm, np.array(C.GRASP_POINT_LOCAL), np.array(C.PEN_TIP_LOCAL)
        px, py = C.PEN_STAND_XY; pg = np.array([px, py, C.PEN_GRASP_Z])
        safe = C.PEN_GRASP_Z + C.SAFE_Z_EXTRA

        # 1) solve the grasp pose, find which way the fingers point, back off along it
        self.q = self._solve(pg, g)                       # (not emitted: just the seed pose)
        q_grasp = self.q.copy()
        R, _ = A.fk(self.q)
        fwd = R @ np.array(C.FINGER_FWD_LOCAL); fwd[2] = 0; fwd /= np.linalg.norm(fwd)
        pre = pg - fwd * C.APPROACH_BACKOFF
        self.cmds = []; self.qmap = {}
        self.cmds.append(("home", None, "home"))
        self.gripper(True)
        # free-space approach: pen-vertical is only enforced softly, seeded from the grasp pose
        self.q = q_grasp; A.w = 0.0
        qs = self._solve(pre + [0, 0, 0.03], g)           # start pose above the pre-grasp point
        self.q = qs; self.cmds.append(("move", q_to_servo(qs), "pre-grasp high"))
        self.qmap[len(self.cmds) - 1] = qs.copy()
        self.goto(pre, g, "descend to pre-grasp")
        self.goto(pg, g, "slide onto pen")
        A.w = C.ORIENT_WEIGHT                             # now level the pen exactly vertical at the grasp pose
        self._emit(self._solve(pg, g), "level at grasp", free=True)
        self.gripper(False)                               # grab the pen
        self.cmds.append(("wait", 0.6, "grip settle"))
        self.goto(pg + [0, 0, 0.05], g, "lift pen out of holder")   # pull straight up

        # 2) write: now the PEN TIP is the controlled point
        ox, oy = C.PAPER_ORIGIN
        up = C.PAPER_Z + C.PEN_UP_LIFT
        for si, st in enumerate(text_strokes(C.TEXT, C.PAPER_ORIGIN, C.LETTER_H, C.LETTER_W, C.LETTER_GAP)):
            x0, y0 = st[0]
            A.w = 0.0                                      # free-space travel: pen tilt not enforced
            self.goto(np.array([x0, y0, up + 0.02]), tip, f"stroke{si} travel", step=0.004)
            A.w = C.ORIENT_WEIGHT                          # level the pen, then go down
            self._emit(self._solve(np.array([x0, y0, up + 0.02]), tip), f"stroke{si} level", free=True)
            self.goto(np.array([x0, y0, up]),         tip, f"stroke{si} above")
            self.goto(np.array([x0, y0, C.PAPER_Z - C.PEN_PRESS]), tip, f"stroke{si} pen down", step=0.001)
            for (x, y) in st[1:]:
                self.goto(np.array([x, y, C.PAPER_Z - C.PEN_PRESS]), tip, f"stroke{si} writing")
            self.goto(np.array([st[-1][0], st[-1][1], up]), tip, f"stroke{si} pen up", step=0.001)
        self.goto(np.array([st[-1][0], st[-1][1], up + 0.04]), tip, "done - lift")
        # 3) put the pen back in the holder, release, retreat
        A.w = 0.0
        # (pen tip is the controlled point while carrying; holder target expressed for the grasp point)
        self.goto(pg + [0, 0, 0.05], g, "return above holder", step=0.004)
        A.w = C.ORIENT_WEIGHT
        self._emit(self._solve(pg + [0, 0, 0.05], g), "level above holder", free=True)
        self.goto(pg, g, "lower pen into holder")
        self.gripper(True)
        self.cmds.append(("wait", 0.5, "release"))
        A.w = 0.0
        self.goto(pre, g, "retreat", step=0.004)
        self.cmds.append(("home", None, "finished"))
        return self.cmds
