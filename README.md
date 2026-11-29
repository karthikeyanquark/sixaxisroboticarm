# Project Overview

This repository contains Python simulations for a 6-axis robotic arm using PyBullet.

The arm is displayed in a 3D environment with:

- A floor and workbench
- Six controllable revolute joints
- Position and inverse-kinematics controls
- A target marker for the arm's end effector
- A small cube in the hand-tracking version
- Optional real-time hand tracking through a webcam
- Virtual left/right camera views and a stereo-depth visualization

There are two simulation scripts:

- `axisrobo.py` provides slider-based XYZ and individual joint control.
- `axisrobo2.py` uses MediaPipe hand tracking to move the virtual arm. It also shows binocular camera views and a depth map. If no usable webcam is detected, it switches to fallback sliders.

# Project Structure

- `axisrobo.py` – Basic 6-axis arm simulation with manual joint sliders and XYZ inverse-kinematics sliders.
- `axisrobo2.py` – Advanced simulation with webcam-based hand tracking, arm target control, a pinch/gripper indicator, and stereo vision views.
- `hand_landmarker.task` – MediaPipe hand-landmark detection model used by `axisrobo2.py`.
- `requirements.txt` – Python package versions required by the project.
- `.gitignore` – Excludes virtual environments, Python cache files, and compiled Python files.

# Prerequisites

## Software

- Python 3.10 or 3.11 is recommended.
- PyBullet requires a desktop environment capable of opening GUI windows.
- Supported platforms:
  - Windows
  - macOS
  - Linux

## Hardware

- A computer with a working graphics display
- A webcam, required only for `axisrobo2.py`

# Installation & Setup

## 1. Install Python

Install Python 3.10 or 3.11 and make sure `pip` is available.

Verify the installation:

```bash
python --version
python -m pip --version
```

Windows may require:

```powershell
py --version
py -m pip --version
```

## 2. Clone the repository

```bash
git clone https://github.com/karthikeyanquark/sixaxisroboticarm.git
cd sixaxisroboticarm
```

If Git prompts for authentication, sign in with an authorized GitHub account that can access the private repository.

## 3. Create a virtual environment

### Windows

```powershell
python -m venv venv
venv\Scripts\activate
```

### macOS or Linux

```bash
python3 -m venv venv
source venv/bin/activate
```

The terminal should show `(venv)` after activation.

## 4. Upgrade pip

```bash
python -m pip install --upgrade pip
```

## 5. Install dependencies

```bash
python -m pip install -r requirements.txt
```

The main libraries installed by this command include:

- `pybullet`
- `opencv-python`
- `opencv-contrib-python`
- `mediapipe`
- `numpy`
- `matplotlib`

# How to Run

Run every command from the repository directory and keep the virtual environment active.

## Basic Slider Simulation

```bash
python axisrobo.py
```

A PyBullet window will open.

### Control modes

At the top of the PyBullet controls, set:

- `Control Mode = 0` — move the arm using XYZ target sliders
- `Control Mode = 1` — control individual joints J1 through J6

### XYZ controls

- **IK Target X** — moves the target forward/backward
- **IK Target Y** — moves the target left/right
- **IK Target Z** — changes the target height
- The red sphere shows the inverse-kinematics target.

### Manual joint controls

- J1: Base rotation
- J2: Shoulder
- J3: Elbow
- J4: Forearm rotation
- J5: Wrist pitch
- J6: Flange rotation

Close the PyBullet window to stop the program.

## Webcam Hand-Tracking Simulation

Connect a webcam, then run:

```bash
python axisrobo2.py
```

Three views may open:

1. **Webcam Hand Tracking** — live camera feed with arm status.
2. **Virtual Binocular Vision** — left view, right view, and stereo-depth map.
3. **PyBullet 3D Simulation** — the virtual robotic arm.

### Hand controls

- Move the **palm** left or right to control the target Y position.
- Move the **palm** up or down to control height.
- Change the distance between the wrist and palm to affect forward position.
- Bring the **thumb tip** and **index fingertip** close together to mark the gripper as closed.
- Separate the fingers to mark the gripper as open.

Press `Q` in an OpenCV window to stop the hand-tracking simulation.

If no webcam is detected, the script prints:

```text
Webcam stream failed — falling back to GUI sliders.
```

It will then use the three fallback sliders in the PyBullet window:

- Fallback Target X
- Fallback Target Y
- Fallback Target Z

# Troubleshooting

## `No module named pybullet`, `cv2`, or `mediapipe`

Make sure the virtual environment is active, then reinstall dependencies:

```bash
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
```

Check that you are using the environment's Python:

```bash
python -m pip show pybullet opencv-python mediapipe
```

## Webcam not detected

- Check that the webcam is connected and enabled.
- Close Zoom, Teams, Discord, or any other application using it.
- Confirm that the camera appears in your operating system's privacy settings.
- Try a different camera index by changing this line in `axisrobo2.py`:

```python
CAMERA_INDEX = 0
```

For example, try `1` or `2` for another camera.

## MediaPipe model is missing

Ensure `hand_landmarker.task` is in the same directory as `axisrobo2.py`.

Run the script from the repository root:

```bash
cd sixaxisroboticarm
python axisrobo2.py
```

## PyBullet window will not open

- Use a local desktop session rather than a headless server.
- Update your graphics drivers.
- Make sure OpenGL is supported.
- Try closing and reopening the virtual desktop or terminal.
- On a remote Linux machine, enable X11 forwarding or use a local graphical environment.

## OpenCV window or camera display is blank

- Confirm that the webcam exposes a valid frame.
- On Windows, the script already disables an MSMF hardware-transform setting for compatibility.
- Try changing `CAMERA_INDEX`.
- If needed, remove or change this line to test another video format:

```python
cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"YUY2"))
```

## Arm arm target is unreachable

The IK targets have limited ranges. Keep the target approximately within:

- X: `0.15` to `0.65`
- Y: `-0.45` to `0.45`
- Z: `0.06` to `0.65`

The end effector may not be able to reach every position, especially near the workbench or at very steep arm angles.

## Package installation fails

Make sure you are using Python 3.10 or 3.11:

```bash
python --version
```

If the virtual environment used another Python version, recreate it:

```bash
python3.11 -m venv venv
```