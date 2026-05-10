# DonkeyCar PyBullet Simulation with Autonomous Line Following

## Motivation / Overview

This project simulates a DonkeyCar — a 1/10-scale autonomous RC car — inside a virtual classroom environment using PyBullet, an open-source physics engine. The goal is to create a realistic simulation where the car can be driven manually with keyboard controls and also drive itself autonomously using a camera-based line-following algorithm.

Why this project? Physical robot testing is slow, expensive, and limited by space. A simulation lets you iterate on control algorithms (like line following, obstacle avoidance, or reinforcement learning) without wearing out hardware or chasing a runaway car down a hallway. The car's URDF model uses real 3D-printed STL files from the DonkeyCar community (Magnet Plate, Roll Cage, Desert Monster brackets), so the simulation closely mirrors the physical build.

This project is useful for anyone working with DonkeyCars, autonomous vehicles at any scale, or anyone who wants to learn how to set up a PyBullet simulation with custom URDF models, onboard camera rendering, and computer vision-based control.

---

## Demonstration

### Simulation Environment

The simulation features a classroom with walls, student desks, and cabinets. A yellow line track is laid on the floor with a mix of straights, 45° diagonals, 90° turns, and a zigzag section to challenge the line-following algorithm.

<!-- Add your screenshots here -->
![Classroom Overview](screenshots/classroom_overview.png)
*The classroom environment with the yellow track and donkey car.*

![Car Close-Up](screenshots/car_closeup.png)
*Close-up of the donkey car showing the STL mesh parts: plate (blue), roll cage (orange), brackets (green).*

### Manual Driving

The car can be driven with WASD keyboard controls. A follow-camera tracks the car, and the user can rotate the view with arrow keys or switch to a free-roaming camera.

<!-- Add your screenshots here -->
![Manual Driving](screenshots/manual_driving.png)
*Driving the car manually through the classroom.*

### Onboard Camera Feed

An OpenCV window displays the live camera feed from the car's perspective, rendered by PyBullet's GPU-accelerated renderer. This is the same feed the line-following algorithm processes.

<!-- Add your screenshots here -->
![Camera Feed](screenshots/camera_feed.png)
*The onboard camera feed showing the yellow line and the algorithm's detection overlay.*

### Autonomous Line Following

When autopilot is engaged (press L), the car uses computer vision to detect the yellow line and steer toward it. The algorithm processes each camera frame through an HSV color mask, finds the centroid of the yellow pixels, and steers proportionally. When the car loses the line at sharp turns, a 3-point turn recovery maneuver kicks in to re-acquire the track.

<!-- Add your screenshots here -->
![Line Following](screenshots/line_following.png)
*The car autonomously following the yellow line. Green dot shows the detected line center.*

![Recovery](screenshots/recovery.png)
*The car performing a 3-point turn recovery after overshooting a 90° turn.*

### Video

[Watch the full demonstration on YouTube](https://www.youtube.com/watch?v=YOUR_VIDEO_ID)

---

## Installation Instructions

### Prerequisites

- Python 3.8 or later
- A GPU with OpenGL support (for PyBullet's hardware renderer)
- pip (Python package manager)

### Step 1: Clone the Repository

```bash
git clone https://github.com/YOUR_USERNAME/YOUR_REPO_NAME.git
cd YOUR_REPO_NAME
```

### Step 2: Create and Activate a Virtual Environment

**Windows:**
```bash
python -m venv cam
cam\Scripts\activate
```

**Mac/Linux:**
```bash
python3 -m venv cam
source cam/bin/activate
```

### Step 3: Install Dependencies

```bash
pip install pybullet opencv-python numpy
```

### Step 4: Verify the File Structure

Make sure all of these files are in the same directory:

---

## How to Run the Code

### Step 1: Activate the Virtual Environment

**Windows:**
```bash
cd C:\Users\YOUR_USERNAME\Desktop\IE482\pybullet
cam\Scripts\activate
```

**Mac/Linux:**
```bash
cd ~/Desktop/IE482/pybullet
source cam/bin/activate
```

You should see `(cam)` at the beginning of your terminal prompt.

### Step 2: Run the Simulation

```bash
python donkeycar_sim.py
```

A PyBullet GUI window will open showing the classroom, and a second OpenCV window will show the onboard camera feed.

### Step 3: Controls

Click on the PyBullet window to give it keyboard focus, then use:

| Key | Action |
|-----|--------|
| W | Accelerate forward |
| S | Reverse |
| A | Steer left |
| D | Steer right |
| Space | Brake |
| L | Toggle autonomous line following on/off |
| F | Toggle follow camera / free camera |
| Arrow Keys | Rotate camera view |
| R | Zoom in |
| T | Zoom out |
| Q | Quit simulation |

### Tunable Parameters

These are defined near the top of `donkeycar_sim.py` and can be adjusted:

| Parameter | Default | Description |
|-----------|---------|-------------|
| `MAX_STEER_ANGLE` | 0.50 | Maximum steering angle in radians |
| `MAX_WHEEL_VEL` | 45.0 | Maximum wheel velocity in rad/s |
| `STEER_FORCE` | 20.0 | Steering torque in N·m |
| `DRIVE_FORCE` | 10.0 | Drive torque in N·m |
| `SPAWN_HEIGHT` | 0.078 | Car spawn height in meters |

---

## References

### Helpful Resources

- [PyBullet Quickstart Guide](https://docs.google.com/document/d/10sXEhzFRSnvFcl3XxNGhnD4N2SedqwdAvK3dsihxVUA) — Official documentation covering URDF loading, camera rendering, joint control, and simulation setup. Essential starting point.
- [PyBullet GitHub Repository](https://github.com/bulletphysics/bullet3) — Source code and example scripts.
- [URDF Specification (ROS Wiki)](http://wiki.ros.org/urdf/XML) — Reference for the URDF XML format used to define the car model (links, joints, meshes, inertias).
- [OpenCV Documentation](https://docs.opencv.org/) — Used for HSV color detection, image processing, and displaying the camera feed.
- [DonkeyCar Documentation](https://docs.donkeycar.com/) — Reference for the physical DonkeyCar platform dimensions, camera setup, and steering conventions.
- [DonkeyCar CAD Parts (Thingiverse)](https://www.thingiverse.com/thing:2566276) — Source of the STL files used for the Magnet Plate, Roll Cage, and Desert Monster brackets.

### Less Helpful Resources

- [PyBullet Forum (Google Groups)](https://groups.google.com/g/bullet-users) — Some useful threads, but many are outdated and the search is difficult to navigate. Stack Overflow was more reliable for specific questions.

---

## Future Work

### Bug Fixes

- **Overshoot on tight consecutive turns:** When two sharp turns are close together, the car can overshoot the second turn before the recovery from the first is fully complete. The frame crop (currently at 65%) helps but doesn't fully solve it. A possible fix would be to dynamically adjust the crop percentage based on the car's current speed — crop more aggressively at higher speeds.

- **Recovery direction guessing:** The 3-point turn recovery relies on `last_error` to guess which direction the turn went. If the line disappears very suddenly (e.g., at a perfect 90° corner where the line exits the frame in one step), `last_error` may be near zero, causing the car to guess the wrong direction. A potential fix would be to maintain a rolling average of the last several error values rather than just the most recent one.

### New Features

- **PID controller for steering:** The current proportional-only steering (`steer = -error * 0.8`) works but can oscillate. Adding integral and derivative terms (full PID) would produce smoother line tracking, especially on curves.

- **Speed modulation based on curvature:** The car currently drives at a fixed throttle. It would be more realistic and effective to slow down on curves and speed up on straights, depending on the amount of steering correction applied.

- **Obstacle avoidance:** Add movable objects (chairs, boxes) to the classroom and combine line following with ultrasonic/LIDAR-style distance sensing to avoid collisions.

- **Reinforcement learning:** Replace the hand-coded line-following algorithm with a trained neural network. PyBullet's `getCameraImage()` could feed frames to a CNN that outputs steering and throttle, trained via imitation learning or reinforcement learning.

- **More realistic classroom:** Add textures to the walls and floor, load detailed furniture meshes, and add lighting variation to make the camera feed more challenging and closer to real-world conditions.

- **Transfer to physical DonkeyCar:** Develop a pipeline to transfer the trained control policy from simulation to the physical car, accounting for the sim-to-real gap in camera images and physics.
