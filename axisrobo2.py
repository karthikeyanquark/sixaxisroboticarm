import os
os.environ["OPENCV_VIDEOIO_MSMF_ENABLE_HW_TRANSFORMS"] = "0"

import time
import math
import cv2
import numpy as np
import pybullet as p
import pybullet_data
import mediapipe as mp
from mediapipe.tasks import python
from mediapipe.tasks.python import vision

CAMERA_INDEX = 0

# --- 1. Initialize PyBullet Simulation (CPU Mode) ---
p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.81)

p.resetDebugVisualizerCamera(
    cameraDistance=1.35,
    cameraYaw=45,
    cameraPitch=-25,
    cameraTargetPosition=[0.25, 0.0, 0.25],
)

p.loadURDF("plane.urdf")
p.loadURDF("table/table.urdf", basePosition=[0.45, 0.0, -0.625], useFixedBase=True)
robot_id = p.loadURDF("xarm/xarm6_robot.urdf", basePosition=[0.0, 0.0, 0.0], useFixedBase=True)
p.loadURDF("cube_small.urdf", basePosition=[0.42, 0.0, 0.025])

revolute_joints = [
    j for j in range(p.getNumJoints(robot_id))
    if p.getJointInfo(robot_id, j)[2] == p.JOINT_REVOLUTE
]
END_EFFECTOR_LINK = revolute_joints[-1]

target_shape = p.createVisualShape(p.GEOM_SPHERE, radius=0.025, rgbaColor=[0, 1, 0, 0.85])
target_marker = p.createMultiBody(baseVisualShapeIndex=target_shape, basePosition=[0.35, 0.0, 0.30])

# Fallback mouse sliders (active automatically if webcam disconnects)
x_slider = p.addUserDebugParameter("Fallback Target X", 0.15, 0.65, 0.35)
y_slider = p.addUserDebugParameter("Fallback Target Y", -0.45, 0.45, 0.00)
z_slider = p.addUserDebugParameter("Fallback Target Z", 0.06, 0.65, 0.30)

# --- 2. Virtual Binocular Stereo Camera Setup (6 cm Baseline) ---
CAM_W, CAM_H = 320, 240
BASELINE = 0.06
PROJ_MATRIX = p.computeProjectionMatrixFOV(fov=60, aspect=CAM_W / CAM_H, nearVal=0.05, farVal=2.0)
stereo_matcher = cv2.StereoSGBM_create(minDisparity=0, numDisparities=48, blockSize=7)

def render_binocular_views():
    left_eye = [0.45, BASELINE / 2, 0.78]
    right_eye = [0.45, -BASELINE / 2, 0.78]
    look_at = [0.38, 0.0, 0.05]
    up_vec = [-1, 0, 0]

    views = []
    for eye in (left_eye, right_eye):
        view_mat = p.computeViewMatrix(eye, look_at, up_vec)
        _, _, rgb, _, _ = p.getCameraImage(
            CAM_W, CAM_H, view_mat, PROJ_MATRIX, renderer=p.ER_TINY_RENDERER
        )
        rgb_arr = np.asarray(rgb, dtype=np.uint8).reshape((CAM_H, CAM_W, 4))[:, :, :3]
        views.append(cv2.cvtColor(rgb_arr, cv2.COLOR_RGB2BGR))

    gray_l = cv2.cvtColor(views[0], cv2.COLOR_BGR2GRAY)
    gray_r = cv2.cvtColor(views[1], cv2.COLOR_BGR2GRAY)
    disparity = stereo_matcher.compute(gray_l, gray_r).astype(np.float32) / 16.0
    disp_norm = cv2.normalize(disparity, None, 0, 255, cv2.NORM_MINMAX, cv2.CV_8U)
    depth_colormap = cv2.applyColorMap(disp_norm, cv2.COLORMAP_JET)
    return np.hstack((views[0], views[1], depth_colormap))

# --- 3. Initialize MediaPipe HandLandmarker ---
base_opts = python.BaseOptions(model_asset_path="hand_landmarker.task")
hand_opts = vision.HandLandmarkerOptions(
    base_options=base_opts,
    running_mode=vision.RunningMode.VIDEO,
    num_hands=1,
    min_hand_detection_confidence=0.6,
    min_tracking_confidence=0.6,
)
landmarker = vision.HandLandmarker.create_from_options(hand_opts)

cap = cv2.VideoCapture(CAMERA_INDEX)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"YUY2"))
time.sleep(0.5)

ret_test, _ = cap.read()
use_cam = cap.isOpened() and ret_test
if not use_cam:
    print("Webcam stream failed — falling back to GUI sliders.")

smooth_target = np.array([0.35, 0.0, 0.30], dtype=np.float32)
ALPHA = 0.25
gripper_closed = False
last_timestamp_ms = 0
downward_orientation = p.getQuaternionFromEuler([math.pi, 0, 0])

# --- 4. Main Real-Time Loop ---
while p.isConnected():
    if use_cam:
        ret, frame = cap.read()
        if ret:
            frame = cv2.flip(frame, 1)
            rgb_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb_frame)

            ts_ms = int(time.perf_counter() * 1000)
            if ts_ms <= last_timestamp_ms:
                ts_ms = last_timestamp_ms + 1
            last_timestamp_ms = ts_ms

            result = landmarker.detect_for_video(mp_image, ts_ms)

            if result.hand_landmarks:
                hand = result.hand_landmarks[0]
                wrist, palm = hand[0], hand[9]
                thumb_tip, index_tip = hand[4], hand[8]

                hand_scale = math.hypot(palm.x - wrist.x, palm.y - wrist.y)
                raw_x = np.clip(0.18 + hand_scale * 1.4, 0.18, 0.62)
                raw_y = np.clip((0.5 - palm.x) * 0.9, -0.42, 0.42)
                raw_z = np.clip((1.0 - palm.y) * 0.72, 0.06, 0.62)

                raw_target = np.array([raw_x, raw_y, raw_z], dtype=np.float32)
                smooth_target = ALPHA * raw_target + (1.0 - ALPHA) * smooth_target

                pinch_dist = math.hypot(thumb_tip.x - index_tip.x, thumb_tip.y - index_tip.y)
                gripper_closed = pinch_dist < 0.05

                h, w, _ = frame.shape
                cv2.circle(frame, (int(palm.x * w), int(palm.y * h)), 8, (0, 255, 0), -1)

            status = f"XYZ: {np.round(smooth_target, 2)} | Gripper: {'CLOSED' if gripper_closed else 'OPEN'}"
            cv2.putText(frame, status, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 0), 2)
            cv2.imshow("1. Webcam Hand Tracking", frame)
    else:
        smooth_target = np.array([
            p.readUserDebugParameter(x_slider),
            p.readUserDebugParameter(y_slider),
            p.readUserDebugParameter(z_slider),
        ], dtype=np.float32)

    p.resetBasePositionAndOrientation(target_marker, smooth_target.tolist(), [0, 0, 0, 1])
    ik_solution = p.calculateInverseKinematics(
        robot_id,
        END_EFFECTOR_LINK,
        smooth_target.tolist(),
        targetOrientation=downward_orientation,
        maxNumIterations=80,
        residualThreshold=1e-4,
    )

    for idx, joint_idx in enumerate(revolute_joints):
        p.setJointMotorControl2(
            bodyIndex=robot_id,
            jointIndex=joint_idx,
            controlMode=p.POSITION_CONTROL,
            targetPosition=ik_solution[idx],
            force=150,
            positionGain=0.10,
            velocityGain=1.0,
        )

    for _ in range(4):
        p.stepSimulation()

    stereo_panel = render_binocular_views()
    cv2.imshow("2. Virtual Binocular Vision (Left | Right | Stereo Depth)", stereo_panel)

    if cv2.waitKey(1) & 0xFF == ord("q"):
        break

if use_cam:
    cap.release()
landmarker.close()
cv2.destroyAllWindows()
p.disconnect()