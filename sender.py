import socket
import threading

import cv2
import numpy as np

# network
PI_IP = "192.168.1.218"
PORT  = 5005
sock  = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

# camera
cap       = None
cap_ready = threading.Event()

def init_camera():
    global cap
    print("  Initializing camera...")
    c = cv2.VideoCapture(0, cv2.CAP_DSHOW)
    c.set(cv2.CAP_PROP_FRAME_WIDTH,  320)
    c.set(cv2.CAP_PROP_FRAME_HEIGHT, 240)
    cap = c
    cap_ready.set()
    print("  Camera ready.")

threading.Thread(target=init_camera, daemon=True).start()

# HSV tuned for white ball
lower_ball = np.array([0,   0, 210])
upper_ball = np.array([179, 40, 255])
kernel     = np.ones((5, 5), np.uint8)

# ball detection confidence
MIN_RADIUS           = 8
MAX_RADIUS           = 60
MIN_AREA             = 200
MIN_CIRCULARITY      = 0.75
CONFIDENCE_THRESHOLD = 2

# tuning parameters
params = {
    "GAIN":       15,
    "DERIV_GAIN": 8,
    "EXPO":       25,
    "HISTORY":    6,
    "INTEG_GAIN": 5,
}

state = 0

def send_command(cmd):
    sock.sendto(f"CMD:{cmd}".encode(), (PI_IP, PORT))

def send_params():
    msg = (f"PARAMS:"
           f"{params['GAIN']/10.0},"
           f"{params['DERIV_GAIN']/10.0},"
           f"{params['EXPO']/10.0},"
           f"{params['HISTORY']},"
           f"{params['INTEG_GAIN']/100.0}")
    sock.sendto(msg.encode(), (PI_IP, PORT))
    print(f"  Params → G:{params['GAIN']/10.0} "
          f"D:{params['DERIV_GAIN']/10.0} "
          f"E:{params['EXPO']/10.0} "
          f"H:{params['HISTORY']} "
          f"I:{params['INTEG_GAIN']/100.0}")

def nothing(x):
    pass

def setup_trackbars():
    cv2.namedWindow("Tuning")
    cv2.createTrackbar("GAIN x10",       "Tuning", params["GAIN"],       50, nothing)
    cv2.createTrackbar("DERIV x10",      "Tuning", params["DERIV_GAIN"], 30, nothing)
    cv2.createTrackbar("EXPO x10",       "Tuning", params["EXPO"],       50, nothing)
    cv2.createTrackbar("HISTORY frames", "Tuning", params["HISTORY"],    20, nothing)
    cv2.createTrackbar("INTEG x100",     "Tuning", params["INTEG_GAIN"], 20, nothing)

def read_trackbars():
    changed  = False
    new_vals = {
        "GAIN":       max(1,  cv2.getTrackbarPos("GAIN x10",       "Tuning")),
        "DERIV_GAIN":          cv2.getTrackbarPos("DERIV x10",      "Tuning"),
        "EXPO":       max(10, cv2.getTrackbarPos("EXPO x10",       "Tuning")),
        "HISTORY":    max(2,  cv2.getTrackbarPos("HISTORY frames",  "Tuning")),
        "INTEG_GAIN":          cv2.getTrackbarPos("INTEG x100",     "Tuning"),
    }
    for key, val in new_vals.items():
        if val != params[key]:
            params[key] = val
            changed     = True
    return changed

def check_confidence(contour, radius):
    score = 0
    if MIN_RADIUS <= radius <= MAX_RADIUS:
        score += 1
    area = cv2.contourArea(contour)
    if area >= MIN_AREA:
        score += 1
    perimeter = cv2.arcLength(contour, True)
    if perimeter > 0:
        circularity = (4 * np.pi * area) / (perimeter ** 2)
        if circularity >= MIN_CIRCULARITY:
            score += 1
    return score

def input_listener():
    global state
    print("\n Commands:")
    print("  0 → Reset servos to 165°")
    print("  1 → Start / resume tracking")
    print("  2 → Pause (hold servo positions)")
    print("  ESC in tracking window → quit\n")
    send_command("0")
    send_params()
    while True:
        cmd = input().strip()
        if cmd == "0":
            state = 0
            send_command("0")
            print("  → Reset")
        elif cmd == "1":
            state = 1
            send_command("1")
            print("  → Running")
        elif cmd == "2":
            state = 2
            send_command("2")
            print("  → Paused")
        else:
            print("  Unknown command. Use 0, 1, or 2.")

threading.Thread(target=input_listener, daemon=True).start()

setup_trackbars()
cv2.namedWindow("Tracking")

print("Waiting for camera...")
cap_ready.wait()
print("Starting.\n")

while True:
    ret, frame = cap.read()
    if not ret:
        break

    frame = cv2.flip(frame, 1)

    # trackbars
    if read_trackbars():
        send_params()

    # ball detection
    blurred = cv2.GaussianBlur(frame, (11, 11), 0)
    hsv     = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
    mask    = cv2.inRange(hsv, lower_ball, upper_ball)
    mask    = cv2.erode(mask,  kernel, iterations=1)
    mask    = cv2.dilate(mask, kernel, iterations=2)

    contours, _ = cv2.findContours(mask.copy(), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    ball_x, ball_y = None, None
    confidence     = 0

    if contours:
        largest          = max(contours, key=cv2.contourArea)
        ((x, y), radius) = cv2.minEnclosingCircle(largest)
        M                = cv2.moments(largest)
        if M["m00"] != 0:
            confidence = check_confidence(largest, radius)
            if confidence >= CONFIDENCE_THRESHOLD:
                ball_x = int(M["m10"] / M["m00"])
                ball_y = int(M["m01"] / M["m00"])
                cv2.circle(frame, (int(x), int(y)), int(radius), (0, 255, 0), 2)
                cv2.circle(frame, (ball_x, ball_y), 5, (0, 0, 255), -1)
            else:
                cv2.circle(frame, (int(x), int(y)), int(radius), (0, 255, 255), 1)

    found = ball_x is not None

    # center & error
    centerX = frame.shape[1] // 2
    centerY = frame.shape[0] // 2
    cv2.circle(frame, (centerX, centerY), 5, (255, 0, 255), -1)

    relX = (ball_x - centerX)  if found else 0
    relY = -(ball_y - centerY) if found else 0

    # auto reset / resume
    if state == 1 and not found:
        send_command("0")
        state = 0
        print("  Ball lost — auto reset")
    elif state == 0 and found:
        send_command("1")
        state = 1
        print("  Ball redetected — resuming")

    # overlay
    state_labels = {0: "RESET", 1: "RUNNING", 2: "PAUSED"}
    state_colors = {0: (0, 165, 255), 1: (0, 255, 0), 2: (0, 0, 255)}
    cv2.putText(frame, f"State: {state_labels[state]}", (10, 50),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, state_colors[state], 2)
    cv2.putText(frame, f"Conf: {confidence}/3", (10, 75),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
    if found:
        cv2.putText(frame, f"X:{relX} Y:{relY}", (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        cv2.line(frame, (centerX, centerY), (ball_x, ball_y), (0, 255, 255), 1)
    else:
        cv2.putText(frame, "No ball", (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

    # send to pi
    if state == 1 and found:
        sock.sendto(f"{relX},{relY}".encode(), (PI_IP, PORT))

    cv2.imshow("Tracking", frame)

    if cv2.waitKey(1) & 0xFF == 27:
        break

cap.release()
cv2.destroyAllWindows()