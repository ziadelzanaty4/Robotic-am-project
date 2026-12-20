# myarm_writer  (ROS 2 Jazzy + MoveIt 2 + RViz)  -  picks a pen and writes RAMZGH

Joints: joint1..joint5 (arm, servo 6..2) + joint_gear1 (gripper, servo 1), from your myarm_description.urdf.

## Install
1. Copy this folder to ~/team11_ws/src/myarm_writer
2. Copy your STL files (base_link.STL, link1..link4.STL, gripperbase.STL, gear/finger/pin STL) into myarm_writer/meshes/
3. cd ~/team11_ws && colcon build --packages-select myarm_writer --symlink-install && source install/setup.bash

## Run (2 terminals, both sourced)
1. ros2 launch myarm_writer demo.launch.py        # RViz + MoveIt + mock controllers
2. ros2 launch myarm_writer write.launch.py       # plans and executes: grab pen, write RAMZGH, put pen back

The paper (white), pen holder (blue) and planned letters (red) appear in RViz on /pen_path.
Change positions/sizes in myarm_writer/config.py (PAPER_ORIGIN, PEN_STAND_XY, LETTER_H, ...), then rebuild.

## Notes
- If the gripper opens/closes the wrong way, swap GRIP_OPEN_RAD / GRIP_CLOSE_RAD in config.py.
- RViz MotionPlanning panel works for manual moves of the 5 joints (KDL is position-only because the arm has 5 joints).
