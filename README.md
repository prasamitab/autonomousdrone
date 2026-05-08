# Autonomous Drone Takeoff and Landing on a Moving Platform

Final Year Project — Department of Computer Science & Engineering | 2025–26

---

## Overview

This project implements a complete autonomous drone landing system on a moving platform entirely in Python. The system integrates four major modules:

- Computer Vision using ArUco Marker Detection
- State Estimation using Extended Kalman Filter (EKF)
- Motion Control using Cascade PID Controller
- Physics Simulation using PyBullet

These modules work together in a real-time closed-loop control system running at 100 Hz.

---

## Key Results

| Test Scenario | Mean Error | Max Error | Within ±10 cm |
|---|---|---|---|
| Hover (stationary) | 0.0 cm | 0.1 cm | 100% |
| Slow Platform (1 m/s) | 1.1 cm | 4.1 cm | 100% |
| Fast Platform (2 m/s) | 2.1 cm | 8.3 cm | 100% |
| Wind Mild (2.5 m/s) | 1.8 cm | 3.8 cm | 100% |
| Wind Max (5 m/s) | 3.4 cm | 4.7 cm | 100% |

---

## Project Structure

```text
WSN/
├── main.py                         # Full integration loop
├── perception/
│   └── aruco_detector.py           # ArUco detection and pose estimation
├── estimation/
│   └── ekf.py                      # Extended Kalman Filter
├── control/
│   └── pid.py                      # Cascade PID controller
├── tests/
│   └── test_validation.py          # Validation test suite
├── utils/
│   └── logger.py                   # CSV logger
├── assets/
│   └── aruco_marker.png            # Marker texture
├── sim/
│   └── moving_platform.py          # Platform motion model
└── README.md
```

---

## Installation

### Prerequisites

- macOS / Linux
- Miniconda or Anaconda

---

### Step 1 — Create Environment

```bash
conda create -n drone_env python=3.10
conda activate drone_env
```

---

### Step 2 — Install PyBullet

```bash
conda install -c conda-forge pybullet
```

---

### Step 3 — Install Dependencies

```bash
pip install filterpy cvxpy mavsdk numpy scipy matplotlib pandas
pip install opencv-contrib-python ultralytics
```

---

### Step 4 — Verify Installation

```bash
python3 -c "
import pybullet, cv2, filterpy, cvxpy, numpy, matplotlib, pandas
print('All libraries installed successfully')
"
```

---

### Step 5 — Generate ArUco Marker

```bash
mkdir -p assets

python3 -c "
import cv2

dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
marker = cv2.aruco.generateImageMarker(dictionary, 0, 512)

bordered = cv2.copyMakeBorder(
    marker, 50, 50, 50, 50,
    cv2.BORDER_CONSTANT,
    value=255
)

cv2.imwrite('assets/aruco_marker.png', bordered)

print('Marker saved successfully')
"
```

---

## Running the Project

### Run Full Simulation

```bash
conda activate drone_env
cd ~/Desktop/MU/ACADEMICS/SEM6/WSN
python3 main.py
```

This opens:
- PyBullet simulation window
- Drone camera feed
- Real-time telemetry overlay

Press `Q` or `Ctrl + C` to stop the simulation.

---

### Run Validation Tests

```bash
python3 tests/test_validation.py
```

This generates:
- Validation performance results
- CSV logs
- Validation graphs

---

### Run ArUco Detector

```bash
python3 perception/aruco_detector.py
```

---

### Run EKF Test

```bash
python3 estimation/ekf.py
```

---

### Run PID Test

```bash
python3 control/pid.py
```

---

## System Architecture

```text
PyBullet → ArUco Detector → EKF → Cascade PID
     ↑                                 ↓
     └────────── Forces Applied ───────┘
```

---

## Control Loop

The system executes the following steps every 10 ms:

1. Platform moves to a new position
2. PyBullet renders a synthetic camera image
3. ArUco marker is detected
4. Pose estimation is computed
5. EKF predicts and updates the state
6. PID controller computes thrust and torques
7. Forces are applied to the drone
8. Physics engine updates the simulation

---

## Key Algorithms

### Extended Kalman Filter (EKF)

State Vector:

```text
[px, py, pz, vx, vy, vz, φ, θ, ψ, ωx, ωy, ωz]
```

Measurement Vector:

```text
[px, py, pz, φ, θ, ψ]
```

Prediction Equation:

```text
x̂⁻ = f(x̂⁺, u)
P⁻ = FPFᵀ + Q
```

Update Equation:

```text
K = P⁻Hᵀ(HP⁻Hᵀ + R)⁻¹
x̂⁺ = x̂⁻ + K(z − h(x̂⁻))
```

---

### Cascade PID Controller

- Outer loop controls position
- Inner loop controls velocity
- Anti-windup implemented
- Output thrust clipped between 0–30 N

PID Gains:

```python
Kp = 5.0
Ki = 0.5
Kd = 2.0
```

---

### ArUco Pose Estimation

- Dictionary: `DICT_4X4_50`
- Marker ID: `0`
- Marker Size: `15 cm`

Output:

```text
tvec = [tx, ty, tz]
```

---

## Physics Model

```text
acc_net = acc_cmd − (kd/m) · vel + wind_acc

vel(t+dt) = vel(t) + acc_net · dt

pos(t+dt) = pos(t) + vel(t+dt) · dt
```

Where:

```text
kd = 0.3 kg/s
m  = 1.0 kg
```

---

## Telemetry Overlay

| Field | Meaning |
|---|---|
| Platform Position | Current platform coordinates |
| Drone Z / Target Z | Drone altitude and target altitude |
| Error | Euclidean landing error |
| Marker Status | Marker detection status |

---

## Validation Scenarios

| Scenario | Configuration |
|---|---|
| Hover | No movement, no wind |
| Slow Platform | 1 m/s platform speed |
| Fast Platform | 2 m/s platform speed |
| Wind Mild | 2.5 m/s wind disturbance |
| Wind Max | 5 m/s wind disturbance |

All validation tests achieved 100% success.

---

## Configuration

```python
DT         = 1.0 / 240.0
TARGET_ALT = 1.5
MASS       = 1.0
DRAG       = 0.3
```

---

## Common Issues and Fixes

| Issue | Fix |
|---|---|
| `No module named pybullet_data` | Use correct PyBullet path |
| `No module named filterpy` | Install filterpy in active environment |
| `Cannot load URDF file` | Check URDF path |
| Drone drifting | Tune drag coefficient |
| Marker not detected | Generate marker texture properly |

---

## Future Extensions

- Hardware deployment using Pixhawk and Raspberry Pi
- YOLO-based markerless landing
- MPC controller using CVXPY
- SLAM-based landing system
- Multi-drone coordination
- Reinforcement learning control

---

## References

1. Garrido-Jurado et al. — ArUco Marker Detection
2. Kalman — Linear Filtering and Prediction
3. Mellinger & Kumar — Quadrotor Control
4. PyBullet Documentation
5. OpenCV ArUco Documentation
6. FilterPy Documentation

---

## Author

PRASAMITA BANGAL
Department of Computer Science & Engineering

---

Built using Python, PyBullet, OpenCV, FilterPy, NumPy, and Matplotlib.
