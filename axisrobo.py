import time
import math
import pybullet as p
import pybullet_data

# 1. Start PyBullet GUI on CPU
p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.81)

p.resetDebugVisualizerCamera(
    cameraDistance=1.35,
    cameraYaw=45,
    cameraPitch=-25,
    cameraTargetPosition=[0.25, 0.0, 0.25],
)

# 2. Load Floor, Workbench Table, and 6-Axis Industrial Arm
p.loadURDF("plane.urdf")
p.loadURDF("table/table.urdf", basePosition=[0.45, 0.0, -0.625], useFixedBase=True)
robot_id = p.loadURDF("xarm/xarm6_robot.urdf", basePosition=[0.0, 0.0, 0.0], useFixedBase=True)

revolute_joints = [
    j for j in range(p.getNumJoints(robot_id))
    if p.getJointInfo(robot_id, j)[2] == p.JOINT_REVOLUTE
]
END_EFFECTOR_LINK = revolute_joints[-1]

target_shape = p.createVisualShape(p.GEOM_SPHERE, radius=0.025, rgbaColor=[1, 0.2, 0.2, 0.85])
target_marker = p.createMultiBody(baseVisualShapeIndex=target_shape, basePosition=[0.35, 0.0, 0.30])

# 3. Add Interactive GUI Sliders
mode_slider = p.addUserDebugParameter("Control Mode (0=IK XYZ, 1=Manual J1-J6)", 0, 1, 0)
x_slider = p.addUserDebugParameter("IK Target X (Forward)", 0.15, 0.65, 0.35)
y_slider = p.addUserDebugParameter("IK Target Y (Left/Right)", -0.45, 0.45, 0.00)
z_slider = p.addUserDebugParameter("IK Target Z (Height)", 0.05, 0.65, 0.30)

joint_sliders = [
    p.addUserDebugParameter("J1 Base (deg)", -180, 180, 0),
    p.addUserDebugParameter("J2 Shoulder (deg)", -115, 115, -20),
    p.addUserDebugParameter("J3 Elbow (deg)", -180, 10, -45),
    p.addUserDebugParameter("J4 Forearm Roll (deg)", -180, 180, 0),
    p.addUserDebugParameter("J5 Wrist Pitch (deg)", -95, 180, 65),
    p.addUserDebugParameter("J6 Flange Rotate (deg)", -180, 180, 0),
]

downward_orientation = p.getQuaternionFromEuler([math.pi, 0, 0])

# 4. Main Simulation Loop
while p.isConnected():
    mode = round(p.readUserDebugParameter(mode_slider))

    if mode == 0:
        target_pos = [
            p.readUserDebugParameter(x_slider),
            p.readUserDebugParameter(y_slider),
            p.readUserDebugParameter(z_slider),
        ]
        p.resetBasePositionAndOrientation(target_marker, target_pos, [0, 0, 0, 1])
        ik_solution = p.calculateInverseKinematics(
            robot_id,
            END_EFFECTOR_LINK,
            target_pos,
            targetOrientation=downward_orientation,
            maxNumIterations=100,
            residualThreshold=1e-4,
        )
        target_angles = ik_solution[:6]
    else:
        target_angles = [math.radians(p.readUserDebugParameter(s)) for s in joint_sliders]

    for idx, joint_idx in enumerate(revolute_joints):
        p.setJointMotorControl2(
            bodyIndex=robot_id,
            jointIndex=joint_idx,
            controlMode=p.POSITION_CONTROL,
            targetPosition=target_angles[idx],
            force=150,
            positionGain=0.08,
            velocityGain=1.0,
        )

    p.stepSimulation()
    time.sleep(1.0 / 240.0)