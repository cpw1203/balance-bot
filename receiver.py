import socket
import math
from collections import deque
from adafruit_servokit import ServoKit

# servo setup
kit = ServoKit(channels=16)
SERVO_1 = 0
SERVO_2 = 1
SERVO_3 = 2

# network
PORT = 5005
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("", PORT))
sock.setblocking(False)   # allows draining stale packets
print("Listening for commands...")

# servo limits
SERVO_MIN = 105
SERVO_MAX = 165
MAX_DIFF  = 30
CENTER    = 135

# control parameters
p = {
    "GAIN":        1.5,   # P: position correction strength
    "DERIV_GAIN":  0.8,   # D: damping (scales up with speed)
    "INTEG_GAIN":  0.05,  # I: persistent offset correction
    "EXPO":        2.5,   # P: curve exponent (gentle near center, sharp at edge)
    "HISTORY_SIZE": 6,    # frames used to estimate velocity
}

# fixed constants
INTEG_LIMIT  = 15.0
INTEG_DEAD   = 10.0
RADIAL_GAIN  = 0.4
BOARD_RADIUS = 80.0

# adaptive scaling
DERIV_VEL_SCALE    = 20.0
INTEG_VEL_SUPPRESS = 10.0

# servo positions
SERVO_POS = {
    SERVO_1: (-30,  80),   # top
    SERVO_2: ( 90, -15),   # right
    SERVO_3: (-60, -80),   # bottom-left
}

# state
history = deque(maxlen=p["HISTORY_SIZE"])
integ   = {SERVO_1: 0.0, SERVO_2: 0.0, SERVO_3: 0.0}

def reset_integral():
    for key in integ:
        integ[key] = 0.0

def set_all_servos(angle):
    kit.servo[SERVO_1].angle = angle
    kit.servo[SERVO_2].angle = angle
    kit.servo[SERVO_3].angle = angle

def apply_servo_limits(t1, t2, t3):
    t1 = max(SERVO_MIN, min(SERVO_MAX, t1))
    t2 = max(SERVO_MIN, min(SERVO_MAX, t2))
    t3 = max(SERVO_MIN, min(SERVO_MAX, t3))
    avg = (t1 + t2 + t3) / 3
    t1 = max(avg - MAX_DIFF, min(avg + MAX_DIFF, t1))
    t2 = max(avg - MAX_DIFF, min(avg + MAX_DIFF, t2))
    t3 = max(avg - MAX_DIFF, min(avg + MAX_DIFF, t3))
    return int(t1), int(t2), int(t3)

def get_velocity():
    if len(history) < 2:
        return 0.0, 0.0
    ox, oy = history[0]
    nx, ny = history[-1]
    n = len(history) - 1
    return (nx - ox) / n, (ny - oy) / n

def compute_servo_angles(cX, cY, vx, vy):
    speed = math.sqrt(vx**2 + vy**2)
    dist  = math.sqrt(cX**2 + cY**2)

    # adaptive gains
    d_gain  = p["DERIV_GAIN"] * (1.0 + speed / DERIV_VEL_SCALE)
    i_gain  = p["INTEG_GAIN"] * max(0.0, 1.0 - speed / INTEG_VEL_SUPPRESS)
    i_limit = INTEG_LIMIT * (0.5 + 0.5 * min(dist / BOARD_RADIUS, 1.0))

    angles = {}
    for servo_id, (sx, sy) in SERVO_POS.items():
        arm_len = math.sqrt(sx**2 + sy**2)
        if arm_len == 0:
            angles[servo_id] = CENTER
            continue

        ux = sx / arm_len
        uy = sy / arm_len

        proj_p = cX * ux + cY * uy

        norm         = max(-1.0, min(1.0, proj_p / BOARD_RADIUS))
        correction_p = math.copysign(abs(norm) ** p["EXPO"], norm) * BOARD_RADIUS * p["GAIN"]

        correction_d = (vx * ux + vy * uy) * d_gain

        if dist < INTEG_DEAD:
            correction_i = integ[servo_id] * i_gain
        else:
            ps = math.copysign(1, integ[servo_id]) if integ[servo_id] != 0 else 0
            cs = math.copysign(1, proj_p)           if proj_p != 0           else 0
            if ps != 0 and cs != 0 and ps != cs:
                integ[servo_id] = 0.0  # zero-crossing reset
            integ[servo_id] = max(-i_limit, min(i_limit, integ[servo_id] + proj_p))
            correction_i = integ[servo_id] * i_gain

        correction_r = proj_p * RADIAL_GAIN if dist > INTEG_DEAD else 0.0

        angles[servo_id] = CENTER - (correction_p + correction_d + correction_i + correction_r)

    return angles[SERVO_1], angles[SERVO_2], angles[SERVO_3]

# startup
state = 0
print("Startup: moving servos to reset position (165°)")
set_all_servos(SERVO_MAX)

while True:
    latest_ball   = None
    latest_cmd    = None
    latest_params = None

    import select
    while True:
        ready, _, _ = select.select([sock], [], [], 0.01)
        if not ready:
            break
        try:
            data, addr = sock.recvfrom(1024)
            msg = data.decode().strip()
            if msg.startswith("CMD:"):
                latest_cmd = msg
            elif msg.startswith("PARAMS:"):
                latest_params = msg
            else:
                latest_ball = msg
        except:
            break

    # process CMD first
    if latest_cmd:
        msg = latest_cmd
    elif latest_params:
        msg = latest_params
    elif latest_ball:
        msg = latest_ball
    else:
        continue

    try:
        msg = msg.strip()
    except:
        continue

    if msg.startswith("CMD:"):
        cmd = msg.split(":")[1]
        if cmd == "0":
            state = 0
            history.clear()
            reset_integral()
            set_all_servos(SERVO_MAX)
            print("CMD: Reset → 165°")
        elif cmd == "1":
            state = 1
            reset_integral()
            print("CMD: Running")
        elif cmd == "2":
            state = 2
            print("CMD: Paused")
        continue

    if msg.startswith("PARAMS:"):
        try:
            parts = msg.split(":")[1].split(",")
            p["GAIN"]        = float(parts[0])
            p["DERIV_GAIN"]  = float(parts[1])
            p["EXPO"]        = float(parts[2])
            new_hist         = int(parts[3])
            p["INTEG_GAIN"]  = float(parts[4])
            if new_hist != p["HISTORY_SIZE"]:
                p["HISTORY_SIZE"] = new_hist
                history = deque(history, maxlen=new_hist)
            print(f"PARAMS → G:{p['GAIN']} D:{p['DERIV_GAIN']} "
                  f"E:{p['EXPO']} H:{p['HISTORY_SIZE']} I:{p['INTEG_GAIN']}")
        except:
            print("Failed to parse PARAMS")
        continue

    if state != 1:
        continue

    try:
        cX, cY = map(float, msg.split(","))
    except:
        continue

    history.append((cX, cY))
    vx, vy = get_velocity()

    t1, t2, t3 = compute_servo_angles(cX, cY, vx, vy)
    t1, t2, t3 = apply_servo_limits(t1, t2, t3)

    print(f"Ball:({cX:.0f},{cY:.0f}) "
          f"Spd:{math.sqrt(vx**2+vy**2):.1f} "
          f"Dist:{math.sqrt(cX**2+cY**2):.0f} | "
          f"S1:{t1}° S2:{t2}° S3:{t3}°")

    kit.servo[SERVO_1].angle = t1
    kit.servo[SERVO_2].angle = t2
    kit.servo[SERVO_3].angle = t3
