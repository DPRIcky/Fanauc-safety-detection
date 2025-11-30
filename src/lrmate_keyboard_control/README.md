# LR Mate Keyboard Control

This package provides keyboard control and camera-based control for the FANUC LR Mate robot in RViz.

## Installation

The package has been built and installed in your workspace.

## Usage - Keyboard Control

You need to run two commands in **two separate terminals**:

### Terminal 1: Launch the robot visualization

```bash
source /home/prajjwal/ws_fanuc/install/setup.bash
ros2 launch lrmate_keyboard_control view_lrmate_control.launch.py robot_model:=lrmate200id
```

This will start:
- Robot State Publisher (publishes robot model)
- Joint State Publisher (relays joint commands)
- RViz2 (visualizes the robot)

### Terminal 2: Run the keyboard control

```bash
source /home/prajjwal/ws_fanuc/install/setup.bash
ros2 run lrmate_keyboard_control keyboard_control
```

This will start the keyboard control node that accepts your key presses.

## Usage - Camera Control

You need to run two commands in **two separate terminals**:

### Terminal 1: Launch the robot visualization

```bash
source /home/prajjwal/ws_fanuc/install/setup.bash
ros2 launch lrmate_keyboard_control camera_control.launch.py robot_model:=lrmate200id
```

### Terminal 2: Run the camera control

```bash
source /home/prajjwal/ws_fanuc/install/setup.bash
ros2 run lrmate_keyboard_control camera_control
```

This will:
- Open your webcam feed in a window
- Divide the feed into 4 quadrants
- Generate random goals in different quadrants
- Move the robot to reach each goal on an imaginary plane in front of it
- Automatically generate new goals when the robot reaches the current one

The camera window shows:
- 4 quadrants (divided by white lines)
- Current goal (green circle)
- Current robot end effector position
- Distance to goal

## Keyboard Controls

Once the keyboard control node is running, you can use these keys:

- **1** / **q** : Increase/Decrease Joint 1 (Base)
- **2** / **w** : Increase/Decrease Joint 2 (Shoulder)
- **3** / **e** : Increase/Decrease Joint 3 (Elbow)
- **4** / **r** : Increase/Decrease Joint 4 (Wrist Roll)
- **5** / **t** : Increase/Decrease Joint 5 (Wrist Bend)
- **6** / **y** : Increase/Decrease Joint 6 (Wrist Twist)
- **h** : Move to home position (all joints at 0)
- **+** / **-** : Increase/Decrease step size
- **ESC** : Quit the keyboard control

## Camera Control Parameters

The camera control uses these workspace parameters (can be adjusted in the code):
- **Plane distance (Z)**: 0.45m from robot base
- **Workspace size**: 0.3m x 0.3m
- **Goal tolerance**: 2cm (20mm)
- **Movement speed**: Smooth interpolation

## Robot Models

Available robot models:
- `lrmate200id` (default)
- `lrmate200id7l` (longer reach version)

## Notes

- The keyboard control must be run directly in a terminal (not through a launch file)
- Make sure to focus on the terminal running the keyboard control to send commands
- The robot will update in real-time in RViz as you press keys
- For camera control, make sure your webcam is connected and accessible
- Press 'q' in the camera window to quit camera control
