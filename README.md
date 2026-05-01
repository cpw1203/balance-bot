# Balancing Board Bot

Vision-based PID control of a ball-on-plate system using a three-DoF parallel manipulator.

A USB RGB camera streams ball position to a laptop, which runs the OpenCV detection pipeline and transmits coordinates over Wi-Fi UDP to a Raspberry Pi 3. The Pi runs the PID controller and drives three hobby servo motors to tilt an acrylic plate and center the ball.

---

## Repository Structure

```
├── sender.py       # Laptop: camera capture, ball detection, trackbar tuning UI, UDP transmitter
└── receiver.py     # Raspberry Pi 3: UDP listener, PID controller, servo output
```

---

## Hardware Requirements

| Component | Details |
|---|---|
| Actuation | 3× hobby servo motors (e.g. MG996R), inward-facing, 120° apart |
| Platform | Acrylic plate on 3-DoF parallel manipulator (asymmetric link lengths) |
| Servo controller | Adafruit PCA9685 16-channel servo driver (I²C) |
| Camera | USB RGB camera, mounted overhead and centered above plate |
| Compute — vision | Laptop running Windows (tested with DirectShow capture) |
| Compute — control | Raspberry Pi 3 (any model with Wi-Fi) |
| Network | Both devices on the same Wi-Fi network |

---

## Software Requirements

### Laptop (`sender.py`)

```
Python 3.x
opencv-python
numpy
```

Install:
```bash
pip install opencv-python numpy
```

### Raspberry Pi (`receiver.py`)

```
Python 3.x
adafruit-circuitpython-servokit
```

Install:
```bash
pip install adafruit-circuitpython-servokit
```

Enable I²C on the Pi (`sudo raspi-config` → Interface Options → I2C → Enable).

---

## Configuration

### Network

In `sender.py`, set `PI_IP` to your Raspberry Pi's IP address:

```python
PI_IP = "192.168.1.218"   # ← change this
PORT  = 5005
```

The receiver binds to `0.0.0.0:5005` and accepts UDP datagrams from any address on the network.

### Servo Mapping

In `receiver.py`, servos are assigned to PCA9685 channels and positioned geometrically around the plate:

```python
SERVO_1 = 0   # top
SERVO_2 = 1   # right
SERVO_3 = 2   # bottom-left
```

Adjust `SERVO_POS` if your physical servo layout differs. Each entry is an `(x, y)` offset vector from the plate center describing the servo arm's axis direction.

### Servo Limits

```python
SERVO_MIN = 105   # degrees — fully raised
SERVO_MAX = 165   # degrees — reset / fully lowered
CENTER    = 135   # degrees — level plate
MAX_DIFF  = 30    # max spread between any servo and the group average
```

Tune these to match your mechanism's safe range of motion before running.

### Ball Color (HSV)

In `sender.py`, the HSV mask is tuned for a white ball under indoor lighting:

```python
lower_ball = np.array([0,   0, 210])
upper_ball = np.array([179, 40, 255])
```

Adjust these values for your ball color. Use a separate HSV range picker script if needed.

---

## Running the System

**1. Start the receiver on the Raspberry Pi:**

```bash
python3 receiver.py
```

The Pi will move all servos to the reset position (165°) and wait for UDP commands.

**2. Start the sender on the laptop:**

```bash
python sender.py
```

Two windows will open:
- **Tracking** — live camera feed with ball detection overlay
- **Tuning** — trackbar sliders for real-time PID parameter adjustment

**3. Use the terminal commands to control state:**

| Command | Effect |
|---|---|
| `0` | Reset — servos return to 165°, tracking paused |
| `1` | Run — PID controller active, servos tracking ball |
| `2` | Pause — servos hold current position |

The system also auto-resets to state `0` when the ball is lost and auto-resumes to state `1` when it is redetected.

---

## PID Tuning

Parameters can be adjusted live using the **Tuning** window trackbars. Changes are transmitted to the Pi automatically.

| Trackbar | Parameter | Effect |
|---|---|---|
| GAIN x10 | `GAIN` | Overall tilt sensitivity. Too high → oscillation. Too low → sluggish. |
| DERIV x10 | `DERIV_GAIN` | Damping opposing ball velocity. Too high → servo jitter. |
| EXPO x10 | `EXPO` | Exponential shaping: gentle near center, aggressive near edge. |
| HISTORY frames | `HISTORY` | Frames averaged for velocity estimate. Higher → smoother but slower. |
| INTEG x100 | `INTEG_GAIN` | Corrects persistent drift. Too high → slow low-frequency oscillation. |

The receiver also implements adaptive scaling: derivative gain increases with ball speed and integral gain is suppressed at high speed to prevent windup during fast motion.

---

## UDP Message Protocol

All communication is plain-text UDP on port 5005.

| Message | Sender | Format | Description |
|---|---|---|---|
| Ball position | laptop | `relX,relY` | Signed pixel offset from frame center (Y axis flipped) |
| Command | laptop | `CMD:N` | State command: 0 = reset, 1 = run, 2 = pause |
| Parameters | laptop | `PARAMS:G,D,E,H,I` | PID params (floats, already scaled) |

---

## Known Limitations

- **Plate area** — the small acrylic plate leaves little margin for oscillation. Even moderate overshoot carries the ball to the edge.
- **Wi-Fi latency** — variable UDP round-trip time introduces timing jitter in servo commands. A wired connection or on-board processing (Pi 4) would reduce this.
- **Manual tuning** — the five PID parameters interact nonlinearly. A grid search with quantitative objectives (settling time, steady-state error) would be more effective than hand-tuning.
- **Lighting sensitivity** — HSV thresholds are tuned for specific indoor lighting. Ambient light changes may require re-tuning `lower_ball` / `upper_ball`.

---

## Authors

Ethan Boor, Jason Moore, Christopher Waschenko  
Department of Computer Science / Robotics, University of Central Florida
