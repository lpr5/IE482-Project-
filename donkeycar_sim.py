"""
donkeycar_sim.py
================
Loads donkeycar.urdf into the classroom environment and provides
basic drive + steer control.

Run:
    python donkeycar_sim.py

Controls (keyboard in PyBullet GUI):
    W / S  — throttle forward / reverse
    A / D  — steer left / right
    Space  — brake (zero throttle)
    Q      — quit
"""

import pybullet as p
import pybullet_data
import time
import os
import numpy as np
import cv2

# ── JOINT INDEX MAP ────────────────────────────────────────────────────
# These names must match the joint names in donkeycar.urdf exactly.
STEER_JOINTS = ["front_left_steer_joint", "front_right_steer_joint"]
DRIVE_JOINTS  = [
    "front_left_wheel_joint",
    "front_right_wheel_joint",
    "rear_left_wheel_joint",
    "rear_right_wheel_joint",
]

# ── TUNABLE PARAMETERS ─────────────────────────────────────────────────
MAX_STEER_ANGLE = 0.50        # radians (~26°). CHANGE to match real car limits.
MAX_WHEEL_VEL   = 45.0        # rad/s  (~0.975 m/s at r=0.065). CHANGE for speed.
STEER_FORCE     = 20.0        # N·m max torque on steering joints
DRIVE_FORCE     = 10.0         # N·m max torque on drive joints
SPAWN_HEIGHT    = 0.078       # m — wheel radius + tiny clearance above floor


def build_joint_map(robot_id):
    """Return {joint_name: joint_index} for every joint in the robot."""
    joint_map = {}
    num_joints = p.getNumJoints(robot_id)
    for i in range(num_joints):
        info = p.getJointInfo(robot_id, i)
        joint_name = info[1].decode("utf-8")
        joint_map[joint_name] = i
    return joint_map


def set_steering(robot_id, joint_map, angle):
    """
    Set both front steering joints to `angle` (radians).
    Positive = left, negative = right.
    CHANGE: swap sign convention if your car steers backward.
    """
    angle = max(-MAX_STEER_ANGLE, min(MAX_STEER_ANGLE, angle))
    for jname in STEER_JOINTS:
        p.setJointMotorControl2(
            bodyUniqueId=robot_id,
            jointIndex=joint_map[jname],
            controlMode=p.POSITION_CONTROL,
            targetPosition=angle,
            force=STEER_FORCE,
        )


def set_throttle(robot_id, joint_map, throttle):
    """
    Set all drive wheels to a velocity proportional to `throttle`.
    throttle: float in [-1, 1]. Positive = forward.
    """
    velocity = throttle * MAX_WHEEL_VEL
    for jname in DRIVE_JOINTS:
        p.setJointMotorControl2(
            bodyUniqueId=robot_id,
            jointIndex=joint_map[jname],
            controlMode=p.VELOCITY_CONTROL,
            targetVelocity=velocity,
            force=DRIVE_FORCE,
        )


def create_box(half_extents, position, color=(0.7, 0.7, 0.7, 1)):
    col = p.createCollisionShape(p.GEOM_BOX, halfExtents=half_extents)
    vis = p.createVisualShape(p.GEOM_BOX, halfExtents=half_extents, rgbaColor=color)
    return p.createMultiBody(0, col, vis, position,
                             p.getQuaternionFromEuler([0, 0, 0]))


def build_classroom():
    """Minimal classroom matching the environment from the tutorial."""
    ROOM_W, ROOM_L, ROOM_H, T = 8.0, 10.0, 3.0, 0.1
    wc = (0.9, 0.9, 0.85, 1)
    create_box([ROOM_W/2, T/2, ROOM_H/2], [0,  ROOM_L/2, ROOM_H/2], wc)
    create_box([ROOM_W/2, T/2, ROOM_H/2], [0, -ROOM_L/2, ROOM_H/2], wc)
    create_box([T/2, ROOM_L/2, ROOM_H/2], [ ROOM_W/2, 0, ROOM_H/2], wc)
    create_box([T/2, ROOM_L/2, ROOM_H/2], [-ROOM_W/2, 0, ROOM_H/2], wc)

    # 2 student desks
    dc = (0.55, 0.35, 0.15, 1)
    create_box([0.30, 0.60, 0.375], [-1.5, -1.0, 0.375], dc)
    create_box([0.30, 0.60, 0.375], [ 1.5, -1.0, 0.375], dc)

    # 3 cabinets along east wall
    cc = (0.75, 0.75, 0.75, 1)
    for y in [-4.0, -2.5, -1.0]:
        create_box([0.20, 0.25, 0.60], [3.5, y, 0.60], cc)

def build_track():
    """
    Lay a yellow line track on the floor with straights, 90° turns,
    and 45° angles to test the line follower.
    """
    TAPE_WIDTH  = 0.05
    TAPE_HEIGHT = 0.002
    TAPE_COLOR  = (1.0, 0.85, 0.0, 1.0)

    # Waypoints forming a complex loop (x, y)
    # Mix of straights, 90° turns, and 45° diagonals
    waypoints = [
        # Start on the right side, heading up
        ( 2.5,  -3.5),
        ( 2.5,  -1.0),
        # 45° diagonal cut toward center
        ( 1.0,   0.5),
        # Short straight heading left
        (-1.0,   0.5),
        # 45° diagonal going up-left
        (-2.0,   1.5),
        # Straight up along left side
        (-2.0,   3.5),
        # 90° right turn across the top
        ( 0.5,   3.5),
        # 45° diagonal heading down-right
        ( 1.5,   2.5),
        # Straight down
        ( 1.5,   1.0),
        # 90° right turn
        ( 3.0,   1.0),
        # Straight down the right side
        ( 3.0,  -1.5),
        # 45° diagonal cutting back
        ( 2.5,  -2.0),
        # Zigzag section
        ( 1.5,  -2.5),
        ( 2.0,  -3.0),
        # Close the loop back to start
        ( 2.5,  -3.5),
    ]

    for i in range(len(waypoints) - 1):
        x1, y1 = waypoints[i]
        x2, y2 = waypoints[i + 1]

        mx = (x1 + x2) / 2
        my = (y1 + y2) / 2
        dx = x2 - x1
        dy = y2 - y1
        length = (dx**2 + dy**2) ** 0.5
        angle = np.arctan2(dy, dx)

        col = p.createCollisionShape(p.GEOM_BOX,
                halfExtents=[length / 2, TAPE_WIDTH / 2, TAPE_HEIGHT / 2])
        vis = p.createVisualShape(p.GEOM_BOX,
                halfExtents=[length / 2, TAPE_WIDTH / 2, TAPE_HEIGHT / 2],
                rgbaColor=TAPE_COLOR)
        p.createMultiBody(
            baseMass=0,
            baseCollisionShapeIndex=col,
            baseVisualShapeIndex=vis,
            basePosition=[mx, my, TAPE_HEIGHT / 2],
            baseOrientation=p.getQuaternionFromEuler([0, 0, angle]),
        )

def get_camera_image(robot_id, joint_map, width=320, height=240):
    """Render an image from the car's onboard camera."""
    # Get camera link position and orientation in world frame
    cam_joint_idx = joint_map["camera_joint"]
    cam_state = p.getLinkState(robot_id, cam_joint_idx)
    cam_pos = cam_state[0]     # world position
    cam_orn = cam_state[1]     # world orientation (quaternion)

    # Convert quaternion to rotation matrix
    rot_matrix = np.array(p.getMatrixFromQuaternion(cam_orn)).reshape(3, 3)

    # Camera looks along +X in its local frame
    forward = rot_matrix @ np.array([1, 0, 0])
    up      = rot_matrix @ np.array([0, 0, 1])

    target = np.array(cam_pos) + 0.1 * forward

    view_matrix = p.computeViewMatrix(
        cameraEyePosition=cam_pos,
        cameraTargetPosition=target.tolist(),
        cameraUpVector=up.tolist(),
    )

    proj_matrix = p.computeProjectionMatrixFOV(
        fov=90,           # wide angle like a real Donkey Car camera
        aspect=width / height,
        nearVal=0.01,
        farVal=10.0,
    )

    _, _, rgb, _, _ = p.getCameraImage(
        width, height,
        viewMatrix=view_matrix,
        projectionMatrix=proj_matrix,
        renderer=p.ER_BULLET_HARDWARE_OPENGL,
    )

    # Convert to BGR for OpenCV
    rgb_array = np.array(rgb, dtype=np.uint8).reshape(height, width, 4)
    bgr = cv2.cvtColor(rgb_array, cv2.COLOR_RGBA2BGR)
    return bgr

# ── LINE FOLLOWER STATE MACHINE ────────────────────────────────────────
follow_state = {
    "mode": "FOLLOW",
    "timer": 0,
    "last_error": 0.0,      # tracks which side the line was on before we lost it
    "last_steer": 0.3,
}

def line_follow(robot_id, joint_map):
    """
    Line-following with smart turn recovery.
    
    Fix 1: Only looks at the bottom third of the frame to prevent
           seeing the line on the far side of tight turns.
    
    Fix 2: When the line is lost, backs up turning AWAY from the
           turn direction, then goes forward turning INTO the turn
           until the line is centered (perpendicular to camera).
    
    States:
      FOLLOW     — normal line tracking
      RECOVER_REV — back up, turning away from where the line was
      RECOVER_FWD — go forward, turning toward the line until centered
    """
    global follow_state
    state = follow_state

    frame = get_camera_image(robot_id, joint_map)
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

    lower_yellow = np.array([20, 100, 100])
    upper_yellow = np.array([35, 255, 255])
    mask = cv2.inRange(hsv, lower_yellow, upper_yellow)

    h, w = mask.shape

    # ── FIX 1: Only look at the bottom third of the frame ──────
    # This prevents the car from locking onto the line on the
    # far side of a tight turn
    mask[:int(h * 0.65), :] = 0

    moments = cv2.moments(mask)
    line_visible = moments["m00"] > 500

    # If we can see the line, calculate where it is
    if line_visible:
        cx = int(moments["m10"] / moments["m00"])
        cy = int(moments["m01"] / moments["m00"])
        error = (cx - w / 2) / (w / 2)  # -1.0 = left, +1.0 = right
    else:
        cx, cy, error = 0, 0, 0.0

    # ── STATE: FOLLOW ──────────────────────────────────────────
    if state["mode"] == "FOLLOW":
        if line_visible:
            steer = -error * 0.8
            throttle = 0.4
            state["last_error"] = error
            state["last_steer"] = steer

            # Debug overlay
            cv2.circle(frame, (cx, cy), 10, (0, 255, 0), -1)
            cv2.line(frame, (w // 2, h), (cx, cy), (0, 255, 0), 2)
            cv2.putText(frame, "FOLLOWING", (10, 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        else:
            # Lost the line — start smart recovery
            state["mode"] = "RECOVER_REV"
            state["timer"] = 0
            throttle = 0.0
            steer = 0.0
            cv2.putText(frame, "LINE LOST", (10, 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)

    # ── STATE: RECOVER_REV ─────────────────────────────────────
    # Back up while turning AWAY from the turn direction.
    # If the line was last seen on the right (error > 0), the turn
    # goes right, so we back up turning LEFT (and vice versa).
    elif state["mode"] == "RECOVER_REV":
        if line_visible and abs(error) < 0.3:
            # Line is back and roughly centered — resume following
            state["mode"] = "FOLLOW"
            state["timer"] = 0
            return line_follow(robot_id, joint_map)

        # Turn AWAY from where the line was
        # Steering is reversed in reverse — wheels go the OPPOSITE
        # direction to get the turn you actually want
        turn_dir = 1.0 if state["last_error"] > 0 else -1.0
        steer = turn_dir * MAX_STEER_ANGLE
        throttle = -0.25  # reverse
        state["timer"] += 1

        cv2.putText(frame, "RECOVER: BACKING UP", (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)

        if state["timer"] > 120:
            state["mode"] = "RECOVER_FWD"
            state["timer"] = 0

    # ── STATE: RECOVER_FWD ─────────────────────────────────────
    # Go forward turning INTO the turn direction until the line
    # is roughly perpendicular (centered in the frame).
    elif state["mode"] == "RECOVER_FWD":
        if line_visible and abs(error) < 0.25:
            # Line is centered — perpendicular to camera, resume following
            state["mode"] = "FOLLOW"
            state["timer"] = 0
            return line_follow(robot_id, joint_map)

        # Turn INTO where the line was (opposite of reverse phase)
        # Going forward now — steer INTO the turn direction
        turn_dir = -1.0 if state["last_error"] > 0 else 1.0
        steer = turn_dir * MAX_STEER_ANGLE
        throttle = 0.25
        state["timer"] += 1

        # If we can see the line but it's not centered yet, show it
        if line_visible:
            cv2.circle(frame, (cx, cy), 10, (0, 255, 255), -1)
            cv2.putText(frame, f"RECOVER: ALIGNING ({error:+.2f})", (10, 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 165, 0), 2)
        else:
            cv2.putText(frame, "RECOVER: TURNING IN", (10, 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 165, 0), 2)

        if state["timer"] > 150:
            # Still can't find it — go back to reverse phase
            state["mode"] = "RECOVER_REV"
            state["timer"] = 0

    # Draw the crop line so you can see what the camera ignores
    crop_y = int(h * 0.65)
    cv2.line(frame, (0, crop_y), (w, crop_y), (100, 100, 255), 1)
    cv2.putText(frame, "crop", (5, crop_y - 5),
                cv2.FONT_HERSHEY_SIMPLEX, 0.3, (100, 100, 255), 1)

    cv2.imshow("Donkey Car Camera", frame)
    cv2.waitKey(1)

    return throttle, steer

def main():
    # ── CONNECT ──────────────────────────────────────────────────────
    client = p.connect(p.GUI)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0, 0, -9.81)

    # Better camera angle for a ground vehicle
    p.resetDebugVisualizerCamera(
        cameraDistance=1.5,
        cameraYaw=45,
        cameraPitch=-25,
        cameraTargetPosition=[0, 0, 0],
    )

    # ── WORLD ────────────────────────────────────────────────────────
    p.loadURDF("plane.urdf")
    build_classroom()
    p.loadURDF("plane.urdf")
    build_classroom()
    build_track()

    # ── LOAD DONKEYCAR ───────────────────────────────────────────────
    # CHANGE: update this path if donkeycar.urdf is elsewhere
    urdf_path = os.path.join(os.path.dirname(__file__), "donkeycar.urdf")

    start_pos  = [2.5, 0, SPAWN_HEIGHT]
    start_orn  = p.getQuaternionFromEuler([0, 0, 1.5708])  # facing +Y, along the track

    car = p.loadURDF(
        urdf_path,
        basePosition=start_pos,
        baseOrientation=start_orn,
        useFixedBase=False,          # False = car can move freely
    )

    joint_map = build_joint_map(car)
    print("Loaded joints:", list(joint_map.keys()))

    # Disable default motor damping on all joints so the car rolls freely
    for jidx in joint_map.values():
        p.setJointMotorControl2(car, jidx,
                                p.VELOCITY_CONTROL, force=0)

    # ── CONTROL LOOP ─────────────────────────────────────────────────
    throttle = 0.0
    steer    = 0.0
    follow_cam = True
    dt       = 1.0 / 240.0
    cam_dist  = 1.5
    cam_yaw   = 45
    cam_pitch = -25
    step_count = 0
    auto_mode  = False

    print("\nControls: W/S=throttle  A/D=steer  Space=brake  Q=quit\n")

    while True:
        keys = p.getKeyboardEvents()

        # W — forward
        if ord("w") in keys and keys[ord("w")] & p.KEY_IS_DOWN:
            throttle = min(throttle + 0.02, 1.0)
        # S — reverse
        elif ord("s") in keys and keys[ord("s")] & p.KEY_IS_DOWN:
            throttle = max(throttle - 0.02, -1.0)
        else:
            # Coast: gradual deceleration
            throttle *= 0.98

        # A — steer left
        if ord("a") in keys and keys[ord("a")] & p.KEY_IS_DOWN:
            steer = min(steer + 0.03, MAX_STEER_ANGLE)
        # D — steer right
        elif ord("d") in keys and keys[ord("d")] & p.KEY_IS_DOWN:
            steer = max(steer - 0.03, -MAX_STEER_ANGLE)
        else:
            # Self-centering steering
            steer *= 0.85

        # Space — brake
        if ord(" ") in keys and keys[ord(" ")] & p.KEY_IS_DOWN:
            throttle = 0.0

        # Q — quit
        if ord("q") in keys and keys[ord("q")] & p.KEY_WAS_TRIGGERED:
            break

        # L — toggle auto line-following mode
        if ord("l") in keys and keys[ord("l")] & p.KEY_WAS_TRIGGERED:
            auto_mode = not auto_mode
            print("Auto mode:", "ON" if auto_mode else "OFF")

        set_steering(car, joint_map, steer)
        set_throttle(car, joint_map, throttle)

        if auto_mode:
            # Autonomous line following
            if step_count % 10 == 0:
                throttle, steer = line_follow(car, joint_map)
            set_steering(car, joint_map, steer)
            set_throttle(car, joint_map, throttle)
        else:
            # Manual control (existing W/A/S/D code already set throttle and steer above)
            set_steering(car, joint_map, steer)
            set_throttle(car, joint_map, throttle)

            # Show camera feed in manual mode too
            if step_count % 10 == 0:
                frame = get_camera_image(car, joint_map)
                cv2.imshow("Donkey Car Camera", frame)
                cv2.waitKey(1)

        step_count += 1

        p.stepSimulation()

        # F — toggle follow camera on/off
        if ord("f") in keys and keys[ord("f")] & p.KEY_WAS_TRIGGERED:
            follow_cam = not follow_cam

        if follow_cam:
            # Arrow keys still work while following
            if p.B3G_LEFT_ARROW in keys and keys[p.B3G_LEFT_ARROW] & p.KEY_IS_DOWN:
                cam_yaw += 1
            if p.B3G_RIGHT_ARROW in keys and keys[p.B3G_RIGHT_ARROW] & p.KEY_IS_DOWN:
                cam_yaw -= 1
            if p.B3G_UP_ARROW in keys and keys[p.B3G_UP_ARROW] & p.KEY_IS_DOWN:
                cam_pitch += 1
            if p.B3G_DOWN_ARROW in keys and keys[p.B3G_DOWN_ARROW] & p.KEY_IS_DOWN:
                cam_pitch -= 1
            if ord("r") in keys and keys[ord("r")] & p.KEY_IS_DOWN:
                cam_dist = max(0.5, cam_dist - 0.05)
            if ord("t") in keys and keys[ord("t")] & p.KEY_IS_DOWN:
                cam_dist += 0.05

            pos, _ = p.getBasePositionAndOrientation(car)
            p.resetDebugVisualizerCamera(cam_dist, cam_yaw, cam_pitch, pos)
        else:
            # Arrow keys to rotate camera when free-roaming
            if p.B3G_LEFT_ARROW in keys and keys[p.B3G_LEFT_ARROW] & p.KEY_IS_DOWN:
                cam_yaw += 1
            if p.B3G_RIGHT_ARROW in keys and keys[p.B3G_RIGHT_ARROW] & p.KEY_IS_DOWN:
                cam_yaw -= 1
            if p.B3G_UP_ARROW in keys and keys[p.B3G_UP_ARROW] & p.KEY_IS_DOWN:
                cam_pitch += 1
            if p.B3G_DOWN_ARROW in keys and keys[p.B3G_DOWN_ARROW] & p.KEY_IS_DOWN:
                cam_pitch -= 1
            # R/T to zoom in/out
            if ord("r") in keys and keys[ord("r")] & p.KEY_IS_DOWN:
                cam_dist = max(0.5, cam_dist - 0.05)
            if ord("t") in keys and keys[ord("t")] & p.KEY_IS_DOWN:
                cam_dist += 0.05

            cam_info = p.getDebugVisualizerCamera()
            cam_target = cam_info[11]
            p.resetDebugVisualizerCamera(cam_dist, cam_yaw, cam_pitch, cam_target)

        # Show onboard camera feed every 10 frames
        if step_count % 10 == 0:
            frame = get_camera_image(car, joint_map)
            cv2.imshow("Donkey Car Camera", frame)
            cv2.waitKey(1)
        step_count += 1
        time.sleep(dt)

    cv2.destroyAllWindows()
    p.disconnect()
    print("Simulation ended.")


if __name__ == "__main__":
    main()
