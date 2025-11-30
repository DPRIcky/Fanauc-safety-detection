# FANUC Robot Control Workspace

ROS2 workspace for FANUC robot control with keyboard and camera-based interfaces.

## Overview

This workspace contains packages for controlling FANUC robots (LR Mate series) in RViz with two control modes:
- **Keyboard Control**: Manual joint control using keyboard inputs
- **Camera Control**: Automatic movement based on webcam feed with goal tracking

## Packages

### `lrmate_keyboard_control`
Custom control package providing:
- Keyboard-based joint control
- Camera-based visual servoing
- Automatic goal generation and tracking

### FANUC Description & Driver Packages
- `fanuc_description/`: Robot URDF models and descriptions
- `fanuc_driver/`: Hardware interface and controllers

## Requirements

- ROS2 (Humble or later)
- Python 3.10+
- OpenCV (`python3-opencv`)
- NumPy < 2.0 (for OpenCV compatibility)

## Installation

1. Clone this repository:
```bash
git clone <your-repo-url>
cd ws_fanuc
```

2. Install dependencies:
```bash
sudo apt update
sudo apt install ros-humble-joint-state-publisher ros-humble-robot-state-publisher
pip3 install "numpy<2" opencv-python
```

3. Build the workspace:
```bash
colcon build
source install/setup.bash
```

## Usage

### Keyboard Control

**Terminal 1** - Launch visualization:
```bash
source install/setup.bash
ros2 launch lrmate_keyboard_control view_lrmate_control.launch.py robot_model:=lrmate200id
```

**Terminal 2** - Run keyboard control:
```bash
source install/setup.bash
ros2 run lrmate_keyboard_control keyboard_control
```

**Controls:**
- `1`/`q`: Joint 1 +/-
- `2`/`w`: Joint 2 +/-
- `3`/`e`: Joint 3 +/-
- `4`/`r`: Joint 4 +/-
- `5`/`t`: Joint 5 +/-
- `6`/`y`: Joint 6 +/-
- `h`: Home position
- `+`/`-`: Adjust step size
- `ESC`: Quit

### Camera Control

**Terminal 1** - Launch visualization:
```bash
source install/setup.bash
ros2 launch lrmate_keyboard_control camera_control.launch.py robot_model:=lrmate200id
```

**Terminal 2** - Run camera control:
```bash
source install/setup.bash
ros2 run lrmate_keyboard_control camera_control
```

The system will:
1. Open your webcam feed
2. Divide the view into 4 quadrants
3. Generate random goals in different quadrants
4. Move the robot to reach each goal on a virtual plane
5. Automatically generate new goals when reached

## Robot Models

Available LR Mate models:
- `lrmate200id` (default)
- `lrmate200id7l` (longer reach)

## Features

- **Visual Servoing**: Maps 2D camera coordinates to 3D robot workspace
- **Inverse Kinematics**: Simple geometric IK solution with joint limits
- **Collision Avoidance**: Elbow-up configuration prevents self-collision
- **Smooth Motion**: Interpolated joint movements
- **Real-time Feedback**: Live position and distance display

## License

Apache-2.0

## Author

Prajjwal Dutta
