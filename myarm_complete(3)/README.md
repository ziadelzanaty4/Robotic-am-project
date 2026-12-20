# myArm RAMZGH writer - complete package (ROS 2 Jazzy + MoveIt + RViz + real arm on Arduino Uno + PCA9685)

Servos: 1 = gripper, 2..6 = wrist ... base (6).  PCA9685 channel = servo number - 1.

CONTENTS
  arduino/arm_driver/arm_driver.ino     main sketch (upload this for writing)
  arduino/servo_sweep/servo_sweep.ino   moves each servo alone (hardware test)
  tools/servo_tool.py                   move one servo by typing angles (calibration)
  ros2_src/myarm_writer/                ROS 2 package (MoveIt config, writer node, serial bridge)

STEP 1 - WIRING (Arduino Uno)
  PCA9685 SDA->A4, SCL->A5, VCC->5V, GND->GND.
  Servo power: separate 5-6 V supply (5 A or more) on the PCA9685 V+ / GND terminal, its GND joined to the Uno GND.
  Never power the servos from the Uno.  Servo 1 on channel 0 ... servo 6 on channel 5.

STEP 2 - ARDUINO
  1. Arduino IDE -> Library Manager -> install "Adafruit PWM Servo Driver Library".
  2. Tools -> Board -> Arduino Uno, Tools -> Port -> /dev/ttyACM0.
  3. Upload arduino/servo_sweep/servo_sweep.ino, open Serial Monitor (115200). Each servo must wiggle alone. Fix wiring until all 6 move.
  4. Upload arduino/arm_driver/arm_driver.ino. Edit cur[] first if your arm must not start at that pose. Close the Serial Monitor.

STEP 3 - INSTALL ROS PACKAGES (once)
  sudo apt install ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-controller-manager ros-jazzy-moveit ros-jazzy-moveit-configs-utils ros-jazzy-moveit-ros-visualization ros-jazzy-robot-state-publisher
  sudo apt install python3-serial        (if the package is not found, python3 -c "import serial" probably already works)
  sudo usermod -aG dialout $USER         (then log out and in)

STEP 4 - BUILD
  1. Copy ros2_src/myarm_writer to ~/team11_ws/src/  (replace the old folder).
  2. Copy your STL files into ~/team11_ws/src/myarm_writer/meshes/ (needed to SEE the arm in RViz).
  3. cd ~/team11_ws && colcon build --packages-select myarm_writer --symlink-install && source install/setup.bash

STEP 5 - CALIBRATE (do not skip: wrong numbers = arm hits the table)
  1. Close everything that uses the Arduino. Run:  python3 tools/servo_tool.py /dev/ttyACM0
  2. Move servos in small steps ("6 95", "2 80", ...). Find for every arm servo the angle at the URDF zero pose and its direction.
  3. Gripper: try "1 60", "1 90", "1 120". Note the fully OPEN angle and the angle CLOSED on the pen (touching, not humming).
  4. Edit ~/team11_ws/src/myarm_writer/config/servo_calibration.yaml (zero_deg, sign, servo_min/max, grip_open_deg, grip_close_deg).
  5. Make cur[] in arm_driver.ino equal to the zero pose, re-upload.
  6. Rebuild (STEP 4.3).

STEP 6 - RUN
  Terminal 1:  ros2 launch myarm_writer demo.launch.py bridge:=dry                       (check printed J lines, arm does not move)
               ros2 launch myarm_writer demo.launch.py bridge:=real port:=/dev/ttyACM0   (real arm)
  Terminal 2:  source /opt/ros/jazzy/setup.bash && source ~/team11_ws/install/setup.bash
               ros2 launch myarm_writer write.launch.py          (waits 8 s, then picks the pen and writes RAMZGH)
  Wait for "Arduino answered PING - connection OK" in terminal 1 before starting terminal 2.
  Emergency: cut the SERVO POWER first, then Ctrl+C both terminals.

PLACEMENT (config.py in the package): paper lower-left corner at x=0.25 m, y=-0.06 m from the base, pen standing tip-down in a holder at x=0.24 m, y=0.14 m.
