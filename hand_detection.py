from collections import deque
import cv2
import mediapipe as mp
import math
import time
    
mp_hands = mp.solutions.hands
mp_draw = mp.solutions.drawing_utils

hands = mp_hands.Hands(
    max_num_hands=1,
    min_detection_confidence=0.7,
    min_tracking_confidence=0.7
)

cap = cv2.VideoCapture(0)





def calculate_angle(a, b, c):
    """Calculate the angle ABC in degrees."""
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

    # Thumb: is it straight, and far from the pinky knuckle?
    thumb_angle = calculate_angle(p[2], p[3], p[4])
    spread = distance(p[4], p[17]) / palm_width if palm_width else 0
    limit = 1.35 if previous[0] else 1.5
    states = [1 if thumb_angle > 140 and spread > limit else 0]

    # Other four fingers
    for i, mcp in enumerate([5, 9, 13, 17], start=1):
        pip, dip, tip = mcp + 1, mcp + 2, mcp + 3

        length = (distance(p[mcp], p[pip]) +
                  distance(p[pip], p[dip]) +
                  distance(p[dip], p[tip]))
        straightness = distance(p[mcp], p[tip]) / length if length else 0
        knuckle = calculate_angle(p[0], p[mcp], p[pip])

        limit = 0.85 if previous[i] else 0.92
        states.append(1 if straightness > limit and knuckle > 130 else 0)

    return states

previous_finger_states = [0, 0, 0, 0, 0]
history = deque(maxlen=7)

def across(p, i):
    """Where point i sits: 0 = index knuckle, 1 = pinky knuckle."""
    axis = [p[17][k] - p[5][k] for k in range(3)]
    point = [p[i][k] - p[5][k] for k in range(3)]
    length = sum(v * v for v in axis)
    return sum(point[k] * axis[k] for k in range(3)) / length if length else 0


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

    shape = fingers[1:]   # ignore the thumb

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


path = deque(maxlen=40)
z_timer = 0

last_accepted = None
candidate = None
stable_frames = 0

STABLE_THRESHOLD = 30

# Letter sequence
letter_buffer = []

# Confirmation
confirmed_text = None

confirm_frames = 0
confirm_triggered = False

CONFIRM_THRESHOLD = 45



while cap.isOpened():
    success, frame = cap.read()

    if not success:
        break

    rgb_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
    results = hands.process(rgb_frame)

    if results.multi_hand_landmarks:
        for hand_landmarks in results.multi_hand_landmarks:

            mp_draw.draw_landmarks(
                frame,
                hand_landmarks,
                mp_hands.HAND_CONNECTIONS
            )

            h, w, _ = frame.shape

            # Display landmark IDs
            for i, landmark in enumerate(hand_landmarks.landmark):
                x = int(landmark.x * w)
                y = int(landmark.y * h)

                cv2.putText(
                    frame, str(i), (x + 5, y - 5),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5, (0, 0, 255), 2
                )
        world_landmarks = results.multi_hand_world_landmarks[0]
        history.append(get_fingers(world_landmarks, previous_finger_states))
        finger_states = [1 if sum(col) > len(history) / 2 else 0
                         for col in zip(*history)]
        previous_finger_states = finger_states

        # Open palm = all five fingers extended
        is_open_palm = finger_states == [1, 1, 1, 1, 1]

        gesture = get_letter(
            world_landmarks,
            hand_landmarks,
            finger_states,
            w,
            h
        )

        # Open palm is a control gesture, not an ASL letter
        if is_open_palm:
            gesture = "Unknown"

        if is_open_palm:
            confirm_frames += 1

            if (
                confirm_frames >= CONFIRM_THRESHOLD
                and not confirm_triggered
                and letter_buffer
            ):
                confirmed_text = "".join(letter_buffer)
                confirm_triggered = True

                print(f"Sequence confirmed: {confirmed_text}")

        else:
            confirm_frames = 0
            confirm_triggered = False
            

        if gesture != "Unknown":
            if gesture == candidate:
                stable_frames += 1
            else:
                candidate = gesture
                stable_frames = 1
            if stable_frames >= STABLE_THRESHOLD and gesture != last_accepted:
                print(f"Accepted letter: {gesture}")
                last_accepted = gesture

        else:
            candidate = None
            stable_frames = 0

        # Z is a movement, so record where the index tip goes
        if finger_states[1:] == [1, 0, 0, 0] and gesture != "G":
            tip = hand_landmarks.landmark[8]
            base = hand_landmarks.landmark[5]
            wrist = hand_landmarks.landmark[0]
            size = math.hypot((base.x - wrist.x) * w, (base.y - wrist.y) * h)
            path.append((tip.x * w, tip.y * h))
            if is_z(path, size):
                z_timer = 30
                path.clear()
        else:
            path.clear()

        if z_timer > 0:
            gesture = "Z"
            z_timer -= 1

    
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
    # Display collected text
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

    # Confirmation status
    if confirmed_text is not None:
        status = f"CONFIRMED: {confirmed_text}"

    elif is_open_palm:
        remaining = max(0, CONFIRM_THRESHOLD - confirm_frames)
        status = f"Confirming: {remaining} frames"

    else:
        status = "Open palm to confirm"

    cv2.putText(
        frame,
        status,
        (20, 190),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.7,
        (0, 255, 255),
        2
    )                       

    cv2.imshow("Hand Detection", frame)

    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

cap.release()
hands.close()
cv2.destroyAllWindows()
