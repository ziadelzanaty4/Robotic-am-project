#!/usr/bin/env python3
"""Move ONE servo at a time by typing angles. Use it to calibrate (zero_deg, sign, gripper open/close, safe limits).
   python3 servo_tool.py /dev/ttyACM0
Type:   <servo 1-6> <angle 0-180>      e.g.   1 90     (gripper)      6 100   (base)
        q = quit
The other servos stay where the Arduino sketch put them (START below must equal cur[] in arm_driver.ino).
Stop the ROS bridge / Serial Monitor first: only ONE program may use the port.  Move in small steps (5-10 deg)."""
import sys, time, serial

port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
START = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]       # servo 1..6, = cur[] in arm_driver.ino

s = serial.Serial(port, 115200, timeout=2)
print("waiting for the Arduino to boot (about 5 s)...")
t0, ok = time.time(), False
while time.time() - t0 < 12:
    line = s.readline().decode(errors="ignore").strip()
    if line: print("Arduino says:", line)
    if line == "READY": ok = True; break
    if line == "NO_PCA9685": sys.exit("PCA9685 not found: check SDA->A4, SCL->A5, VCC, GND")
if not ok: sys.exit("No READY from the Arduino: upload arm_driver.ino and close the Serial Monitor.")
cur = START[:]
print(__doc__.split("Type:")[1].split("The other")[0])
while True:
    t = input("servo angle> ").split()
    if not t: continue
    if t[0].lower() == "q": break
    try:
        n, a = int(t[0]), float(t[1]); assert 1 <= n <= 6
    except Exception:
        print("  type e.g.  6 95"); continue
    cur[n - 1] = max(0.0, min(180.0, a))
    s.write(("J " + " ".join(f"{x:.1f}" for x in cur) + " 20\n").encode())
    print("  reply:", s.readline().decode(errors="ignore").strip())
