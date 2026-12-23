
import argparse
from collections import deque
import math
import os
import subprocess

PKG_NAME = "ramzgh_writer_cv"
DRY_RUN = True   # True = only plan, the arm does not move. Pass --execute to draw.


def get_config_path():
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory(PKG_NAME), "config", "robot.yaml")
    except Exception:
        prefix = subprocess.check_output(
            ["ros2", "pkg", "prefix", PKG_NAME], text=True
        ).strip()
        return os.path.join(prefix, "share", PKG_NAME, "config", "robot.yaml")


def send_to_arm(text, config_file, dry_run):
    execute = "false" if dry_run else "true"
    return subprocess.Popen([
        "ros2", "run", PKG_NAME, "writer",
        "--ros-args", "--params-file", config_file,
        "-p", f"execute:={execute}",
        "-p", f"text:={text}",
    ])


# -------------------- Hand Calculations --------------------

def calculate_angle(a, b, c):
    ba = [a[i] - b[i] for i in range(3)]
    bc = [c[i] - b[i] for i in range(3)]

    dot = sum(ba[i] * bc[i] for i in range(3))

    mag_ba = math.sqrt(sum(v * v for v in ba))
    mag_bc = math.sqrt(sum(v * v for v in bc))

    if mag_ba == 0 or mag_bc == 0:
        return 0

    cosine = dot / (mag_ba * mag_bc)
    cosine = max(-1, min(1, cosine))

    return math.degrees(math.acos(cosine))


def distance(a, b):
    return math.sqrt(sum((a[i] - b[i]) ** 2 for i in range(3)))


def get_fingers(hand_landmarks, previous):
    p = [[lm.x, lm.y, lm.z] for lm in hand_landmarks.landmark]

    palm_width = distance(p[5], p[17])

    # Thumb
    thumb_angle = calculate_angle(p[2], p[3], p[4])
    spread = distance(p[4], p[17]) / palm_width if palm_width else 0

    limit = 1.35 if previous[0] else 1.5

    states = [
        1 if thumb_angle > 140 and spread > limit else 0
    ]

    # Other four fingers
    for i, mcp in enumerate([5, 9, 13, 17], start=1):

        pip, dip, tip = mcp + 1, mcp + 2, mcp + 3

        length = (
            distance(p[mcp], p[pip]) +
            distance(p[pip], p[dip]) +
            distance(p[dip], p[tip])
        )

        straightness = (
            distance(p[mcp], p[tip]) / length if length else 0
        )

        knuckle = calculate_angle(p[0], p[mcp], p[pip])

        limit = 0.85 if previous[i] else 0.92

        states.append(
            1 if straightness > limit and knuckle > 130 else 0
        )

    return states


# -------------------- Control Gesture Detection --------------------

def get_control_gesture(image_landmarks, fingers, w, h):

    # Open palm: all five fingers extended
    if fingers == [1, 1, 1, 1, 1]:
        return "CLEAR"

    # Thumbs up/down: thumb extended, other fingers folded
    if fingers == [1, 0, 0, 0, 0]:

        thumb_mcp = image_landmarks.landmark[2]
        thumb_tip = image_landmarks.landmark[4]

        wrist = image_landmarks.landmark[0]
        middle_mcp = image_landmarks.landmark[9]

        hand_size = math.hypot(
            (middle_mcp.x - wrist.x) * w,
            (middle_mcp.y - wrist.y) * h
        )

        thumb_direction = (
            thumb_tip.y - thumb_mcp.y
        ) * h

        threshold = 0.15 * hand_size

        # Thumb points upward
        if thumb_direction < -threshold:
            return "CONFIRM"

        # Thumb points downward
        elif thumb_direction > threshold:
            return "DELETE"

    return None


# -------------------- ASL Recognition --------------------

def across(p, i):
    axis = [p[17][k] - p[5][k] for k in range(3)]
    point = [p[i][k] - p[5][k] for k in range(3)]

    length = sum(v * v for v in axis)

    return (
        sum(point[k] * axis[k] for k in range(3)) / length
        if length else 0
    )


def is_z(path, size):

    if len(path) < 10:
        return False

    strokes = []
    anchor = path[0][0]

    for x, y in path:

        move = x - anchor

        if abs(move) > 0.4 * size:

            direction = 1 if move > 0 else -1

            if not strokes or strokes[-1] != direction:
                strokes.append(direction)

            anchor = x

    moved_down = path[-1][1] - path[0][1] > 0.5 * size

    return len(strokes) >= 3 and moved_down


def get_letter(world, image, fingers, w, h):

    p = [[lm.x, lm.y, lm.z] for lm in world.landmark]
    lm = image.landmark

    dx = (lm[8].x - lm[5].x) * w
    dy = (lm[8].y - lm[5].y) * h

    sideways = abs(dx) > abs(dy)

    shape = fingers[1:]

    if shape == [0, 0, 0, 0]:
        return "M" if across(p, 4) > 0.45 else "A"

    if shape == [1, 1, 0, 0]:

        if across(p, 8) > across(p, 12) - 0.05:
            return "R"

        if sideways:
            return "H"

    if shape == [1, 0, 0, 0] and sideways:
        return "G"

    return "Unknown"


def main():
    import cv2
    import mediapipe as mp

    parser = argparse.ArgumentParser(description="ASL gesture recognizer for ramzgh_writer_cv")
    parser.add_argument("--execute", action="store_true", help="Move the real arm (default: dry run)")
    parser.add_argument("--camera", type=int, default=0, help="OpenCV camera index (default: 0)")
    args = parser.parse_args()

    dry_run = DRY_RUN and not args.execute
    config_file = get_config_path()
    mode_label = "DRY RUN" if dry_run else "LIVE EXECUTE"
    print(f"[{PKG_NAME}] mode={mode_label}, config={config_file}, camera={args.camera}")
    print("Letters: R, A, M, Z (draw Z in air), G, H | Controls: thumbs up=CONFIRM, thumbs down=DELETE, open palm=CLEAR | q=quit")

    mp_hands = mp.solutions.hands
    mp_draw = mp.solutions.drawing_utils
    hands = mp_hands.Hands(
        max_num_hands=1,
        min_detection_confidence=0.7,
        min_tracking_confidence=0.7
    )

    cap = cv2.VideoCapture(args.camera)
    if not cap.isOpened():
        hands.close()
        raise RuntimeError(f"Could not open camera {args.camera}")

    arm_process = None
    last_arm_result = None

    def arm_is_busy():
        return arm_process is not None and arm_process.poll() is None

    previous_finger_states = [0, 0, 0, 0, 0]
    history = deque(maxlen=7)

    path = deque(maxlen=40)
    z_timer = 0

    # Letter recognition
    last_accepted = None
    candidate = None
    stable_frames = 0

    STABLE_THRESHOLD = 30

    # Sequence
    letter_buffer = []
    confirmed_text = None

    # Control gestures
    control_candidate = None
    control_frames = 0
    control_triggered = False

    CONTROL_THRESHOLDS = {
        "CONFIRM": 45,
        "DELETE": 30,
        "CLEAR": 45
    }

    # -------------------- Main Loop --------------------
    try:
        while cap.isOpened():

            success, frame = cap.read()
            if not success:
                break

            # Track finished writer subprocess result
            if arm_process is not None and arm_process.poll() is not None:
                rc = arm_process.returncode
                last_arm_result = "ok" if rc == 0 else f"error (code {rc})"
                print(f"Writer finished: {last_arm_result}")
                arm_process = None

            h, w, _ = frame.shape

            gesture = "Unknown"
            control_gesture = None

            rgb_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            results = hands.process(rgb_frame)

            if results.multi_hand_landmarks:

                hand_landmarks = results.multi_hand_landmarks[0]

                mp_draw.draw_landmarks(
                    frame,
                    hand_landmarks,
                    mp_hands.HAND_CONNECTIONS
                )

                # Display landmark IDs
                for i, landmark in enumerate(hand_landmarks.landmark):
                    x = int(landmark.x * w)
                    y = int(landmark.y * h)
                    cv2.putText(
                        frame,
                        str(i),
                        (x + 5, y - 5),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.5,
                        (0, 0, 255),
                        2
                    )

                world_landmarks = results.multi_hand_world_landmarks[0]

                # Finger detection and smoothing
                history.append(
                    get_fingers(
                        world_landmarks,
                        previous_finger_states
                    )
                )

                finger_states = [
                    1 if sum(col) > len(history) / 2 else 0
                    for col in zip(*history)
                ]

                previous_finger_states = finger_states

                # -------------------- Detect Controls --------------------

                control_gesture = get_control_gesture(
                    hand_landmarks,
                    finger_states,
                    w,
                    h
                )

                if control_gesture is not None:

                    # Reset normal letter recognition
                    candidate = None
                    stable_frames = 0

                    if control_gesture == control_candidate:
                        control_frames += 1
                    else:
                        control_candidate = control_gesture
                        control_frames = 1
                        control_triggered = False

                    threshold = CONTROL_THRESHOLDS[control_gesture]

                    if control_frames >= threshold and not control_triggered:
                        control_triggered = True

                        # CONFIRM
                        if control_gesture == "CONFIRM" and letter_buffer:
                            if arm_is_busy():
                                print("Arm is still drawing, wait until it finishes")
                            else:
                                confirmed_text = "".join(letter_buffer)
                                print(f"Sequence confirmed ({mode_label}): {confirmed_text}")
                                last_arm_result = None
                                arm_process = send_to_arm(confirmed_text, config_file, dry_run)
                                letter_buffer.clear()
                                last_accepted = None

                        # DELETE LAST LETTER
                        elif control_gesture == "DELETE":
                            if letter_buffer:
                                deleted = letter_buffer.pop()
                                confirmed_text = None
                                last_accepted = None
                                print(f"Deleted letter: {deleted}")
                            else:
                                print("Nothing to delete!")

                        # CLEAR ENTIRE SEQUENCE
                        elif control_gesture == "CLEAR":
                            letter_buffer.clear()
                            confirmed_text = None
                            last_accepted = None
                            print("Sequence cleared!")

                else:

                    control_candidate = None
                    control_frames = 0
                    control_triggered = False

                    # -------------------- ASL Letter Recognition --------------------

                    gesture = get_letter(
                        world_landmarks,
                        hand_landmarks,
                        finger_states,
                        w,
                        h
                    )

                    # -------------------- Z Detection --------------------

                    if finger_states[1:] == [1, 0, 0, 0] and gesture != "G":
                        tip = hand_landmarks.landmark[8]
                        base = hand_landmarks.landmark[5]
                        wrist = hand_landmarks.landmark[0]
                        size = math.hypot(
                            (base.x - wrist.x) * w,
                            (base.y - wrist.y) * h
                        )
                        path.append((tip.x * w, tip.y * h))
                        if is_z(path, size):
                            z_timer = 30
                            path.clear()
                    else:
                        path.clear()

                    if z_timer > 0:
                        gesture = "Z"
                        z_timer -= 1

                    # -------------------- Accept Letters --------------------

                    if gesture != "Unknown":
                        if gesture == candidate:
                            stable_frames += 1
                        else:
                            candidate = gesture
                            stable_frames = 1

                        if stable_frames >= STABLE_THRESHOLD and gesture != last_accepted:
                            print(f"Accepted letter: {gesture}")
                            letter_buffer.append(gesture)
                            confirmed_text = None
                            last_accepted = gesture
                    else:
                        candidate = None
                        stable_frames = 0

                # -------------------- Display Hand Information --------------------

                cv2.putText(
                    frame,
                    f"Gesture: {gesture}",
                    (20, 100),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    1,
                    (255, 0, 0),
                    2
                )

                cv2.putText(
                    frame,
                    f"Fingers: {finger_states}",
                    (20, 50),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    1,
                    (0, 255, 0),
                    2
                )

                if control_gesture is not None:
                    threshold = CONTROL_THRESHOLDS[control_gesture]
                    remaining = max(0, threshold - control_frames)
                    control_status = f"{control_gesture}: {remaining} frames"
                else:
                    control_status = "No control gesture"

                cv2.putText(
                    frame,
                    control_status,
                    (20, 230),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.7,
                    (255, 255, 0),
                    2
                )

            else:

                # Reset tracking when the hand disappears
                history.clear()
                previous_finger_states = [0, 0, 0, 0, 0]
                candidate = None
                stable_frames = 0
                last_accepted = None
                control_candidate = None
                control_frames = 0
                control_triggered = False
                path.clear()
                z_timer = 0

            # -------------------- Display Collected Text --------------------

            current_text = "".join(letter_buffer)
            cv2.putText(
                frame,
                f"Text: {current_text}",
                (20, 150),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.9,
                (0, 255, 0),
                2
            )

            # -------------------- Display Confirmation --------------------

            if confirmed_text is not None:
                status = f"CONFIRMED: {confirmed_text}"
            else:
                status = "Use thumbs up to confirm"

            cv2.putText(
                frame,
                status,
                (20, 190),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (0, 255, 255),
                2
            )

            if arm_is_busy():
                arm_status = f"ARM ({mode_label}): DRAWING..."
            elif last_arm_result is not None:
                arm_status = f"ARM ({mode_label}): {last_arm_result}"
            else:
                arm_status = f"ARM ({mode_label}): ready"

            cv2.putText(
                frame,
                arm_status,
                (20, 270),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 165, 255),
                2
            )

            # -------------------- Display Camera --------------------
            frame_resized = cv2.resize(frame, (1280, 720))
            cv2.imshow("Hand Detection", frame_resized)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break
    finally:
        cap.release()
        hands.close()
        cv2.destroyAllWindows()
        if arm_is_busy():
            print("Note: writer subprocess is still running; wait or press Ctrl+C in its terminal to cancel.")


if __name__ == "__main__":
    main()