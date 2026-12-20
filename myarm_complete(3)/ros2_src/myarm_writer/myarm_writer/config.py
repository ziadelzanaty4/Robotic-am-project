"""
config.py  -  EVERYTHING you may need to tune is in this file.
Servo numbering (yours):  1 = gripper ... 6 = base.
URDF joint  ->  servo:  joint1(base)=6, joint2=5, joint3=4, joint4=3, joint5=2, gripper=1
"""
import math

# ------------------------------------------------------------------ serial

# ------------------------------------------------------------------ URDF
ARM_JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5"]   # base -> wrist
TIP_LINK = "gripperbase"

# servo number for each arm joint (same order as ARM_JOINTS)
JOINT_TO_SERVO = [6, 5, 4, 3, 2]
GRIPPER_SERVO = 1

# ------------------------------------------------------------------ servo calibration
# servo_angle(deg) = ZERO_DEG[i] + SIGN[i] * degrees(joint_angle)
# ZERO_DEG = the servo angle when the real arm is in the URDF "zero" pose (all joints q=0).
# SIGN     = +1 / -1 if the real servo turns the opposite way to the URDF joint.
# Order = same as ARM_JOINTS.  >>> CALIBRATE THESE with calibrate.py <<<
ZERO_DEG = [90, 90, 0, 90, 90]
SIGN     = [+1, +1, +1, +1, +1]

GRIPPER_OPEN_DEG = 120        # servo 1 angle when fully open
GRIPPER_CLOSE_DEG = 60        # servo 1 angle when closed on the pen (tune so it grips, not crushes)

# ------------------------------------------------------------------ pen / gripper geometry (gripperbase frame, metres)
# The jaw hinge axes are ~ the gripperbase Z axis, so a pen held between the jaws lies ALONG local Z.
GRASP_POINT_LOCAL = (0.050, 0.030, 0.0)   # point between the two fingertips where the pen is squeezed
PEN_TIP_LOCAL     = (0.050, 0.030, -0.090) # pen tip = grasp point moved along the pen by (tip length) -> TUNE
FINGER_FWD_LOCAL  = (1.0, 0.0, 0.0)       # direction the fingers point (approach direction)

# ------------------------------------------------------------------ workspace (BASE frame, metres; x forward, y left, z up)
PAPER_Z      = 0.000          # height of the paper surface (pen tip touches here). Base_link origin is at the table.
PAPER_ORIGIN = (0.250, -0.060)  # (x, y) lower-left corner of the text line (reachable zone found from your URDF)
PEN_UP_LIFT  = 0.010          # how high the pen lifts between strokes
PEN_PRESS    = 0.000          # push slightly "into" paper (e.g. 0.001) if the pen does not mark

LETTER_H = 0.020              # letter height (m)  -> 20 mm
LETTER_W = 0.014              # letter width
LETTER_GAP = 0.006            # gap between letters
TEXT = "RAMZGH"

# pen holder: pen stands vertical in a holder, tip down
PEN_STAND_XY   = (0.240, 0.140)   # (x, y) of the pen axis in the base frame (pen stands tip-down on the table)
PEN_GRASP_Z    = 0.090            # grasp height = distance from pen tip to the jaws (pen tip rests on the table)
PEN_LENGTH_ABOVE_TIP = 0.090      # distance grasp point -> pen tip once grabbed (= |PEN_TIP_LOCAL - GRASP_POINT_LOCAL|)
APPROACH_BACKOFF = 0.045          # how far back along the finger direction we start before grabbing
SAFE_Z_EXTRA = 0.060              # lift height after grabbing

# ------------------------------------------------------------------ motion
STEP = 0.0015                 # cartesian interpolation step while writing (m)
PEN_AXIS_WORLD = (0.0, 0.0, -1.0)  # pen must point straight down
ORIENT_WEIGHT = 0.04          # how strongly IK keeps the pen vertical
MAX_JOINT_STEP_DEG = 15.0     # abort if IK wants a bigger jump between two waypoints

# ------------------------------------------------------------------ ROS 2 specific
GRIPPER_JOINT = "joint_gear1"
GRIP_OPEN_RAD = -0.2      # joint_gear1 (limits -0.275 .. 0.7). Swap the two values if the jaws move the wrong way.
GRIP_CLOSE_RAD = 0.6
WRITE_SPEED = 0.35        # rad/s while the pen touches the paper
TRAVEL_SPEED = 1.0        # rad/s otherwise
