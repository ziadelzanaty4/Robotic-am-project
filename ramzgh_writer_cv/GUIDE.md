# RAMZGH writer: MoveIt + RViz + Real 5-DOF Arm Guide

## Architecture
- **Model:** 5-DOF `myarm_description.urdf` (`joint1`..`joint5` + `joint_gear1` gripper) with the real `.STL` meshes and a fixed `pen_tip` link attached to `gripperbase`.
- **Kinematics & collisions:** MoveIt `move_group` (`kdl_kinematics_plugin`) via `/compute_ik`, `/compute_fk`, `/apply_planning_scene`, and `/check_state_validity`. No custom IK code is used.
- **Execution:** `writer` -> `/arm_controller/follow_joint_trajectory` -> `driver` -> USB serial -> Arduino Uno -> PCA9685 -> servos.
- **RViz Execute button:** Also enabled (`action_ns: follow_joint_trajectory` and `default: true` are set in `my_robot_moveit_config/config/moveit_controllers.yaml`).
- **Startup position:** All 6 servos start at `0.0 deg` (`0.0 rad`) in the Arduino firmware, `robot.yaml`, `initial_positions.yaml`, and MoveIt SRDF `home`.
- **Important:** Never run `demo.launch.py` or `spawn_controllers.launch.py` alongside `real.launch.py` (the `driver` replaces `ros2_control`).

**Safety:** Keep a hand on the servo power switch as your emergency stop.

## 1. Build
```bash
cd ~/team11_ws
colcon build --packages-select myarm_description my_robot_moveit_config ramzgh_writer --symlink-install
source install/setup.bash
```

## 2. Flash Arduino Firmware
Open `src/ramzgh_writer/firmware/arm_firmware/arm_firmware.ino` in Arduino IDE (or `arduino-cli`):
- Install **Adafruit PWM Servo Driver Library**.
- Board: Arduino Uno, baud `115200`, line ending `Newline`.
- Upload, open Serial Monitor:
  - `PING` -> `OK PONG`
  - `SCAN` -> `OK 0x40` (`0x70` is also normal)
  - Calibrate each servo one at a time using `U <ch> <us>` (e.g. `U 5 1500`). Verify `zeroUs` (pulse for URDF `0 deg`), `usPerDeg` sign (matches URDF positive direction), and `minDeg`/`maxDeg`.
  - Close the Serial Monitor before launching ROS!

## 3. Launch MoveIt + RViz + Real Driver
Terminal A:
```bash
cd ~/team11_ws && source install/setup.bash
ros2 launch ramzgh_writer real.launch.py
```
Terminal B:
```bash
cd ~/team11_ws && source install/setup.bash
ros2 topic echo /joint_states --once
ros2 service call /servo/enable std_srvs/srv/Trigger
```
Hold the arm near zero pose before enabling: `/servo/enable` moves each servo sequentially to `0.0 deg`.

## 4. Verify Joint Mapping (one servo at a time)
```bash
ros2 topic pub --once /servo/jog std_msgs/msg/Float64MultiArray "{data: [5, 5.0]}"
```
Data is `[servo_index, degrees]` (`0` = gripper, `1` = `joint5`, ..., `5` = `joint1`). Test `+5`, `-5`, `0` for each joint and confirm direction matches RViz. Then set `mapping_verified: true` in `src/ramzgh_writer/config/robot.yaml` and restart Terminal A.

## 5. Plan (Dry Run) and Draw `RAMZGH`
In RViz, add a **Marker** display on `/pen_path` (Durability: Transient Local) to preview the letters in red.

Dry run (no motion):
```bash
CFG=$(ros2 pkg prefix ramzgh_writer)/share/ramzgh_writer/config/robot.yaml
ros2 run ramzgh_writer writer --ros-args --params-file $CFG -p text:=point
ros2 run ramzgh_writer writer --ros-args --params-file $CFG -p text:=RAMZGH
```
Execute (start with `paper_z` raised by `0.02` in the air first, then lower to the paper):
```bash
ros2 run ramzgh_writer writer --ros-args --params-file $CFG -p execute:=true -p text:=point
ros2 run ramzgh_writer writer --ros-args --params-file $CFG -p execute:=true -p text:=square
ros2 run ramzgh_writer writer --ros-args --params-file $CFG -p execute:=true -p text:=RAMZGH
```
Ctrl+C cancels the trajectory and holds position.

## Tuning Notes
- Pen tip offset relative to `gripperbase`: edit `pen_x`, `pen_y`, `pen_z` defaults in `my_robot_moveit_config/config/myarm_280.urdf.xacro` (currently `0.050, 0.030, -0.090`).
- Paper position/size: edit `paper_x`, `paper_y`, `paper_z`, `paper_yaw_deg`, `letter_width`, `letter_height`, `letter_spacing` in `ramzgh_writer/config/robot.yaml`.
