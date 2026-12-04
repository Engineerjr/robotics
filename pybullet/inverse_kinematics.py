import time
import numpy as np
import pybullet as p
import pybullet_data
from PIL import Image


def main():
    # Connect in DIRECT mode for fast headless rendering
    physics_client = p.connect(p.DIRECT)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0, 0, -9.81)

    # Load plane and a 7-DOF KUKA iiwa arm
    p.loadURDF("plane.urdf")
    robot_id = p.loadURDF("kuka_iiwa/model.urdf", basePosition=[0, 0, 0], useFixedBase=True)

    # Visual marker (red sphere) to show the target end-effector position
    target_visual = p.createVisualShape(
        shapeType=p.GEOM_SPHERE,
        radius=0.03,
        rgbaColor=[1.0, 0.1, 0.1, 0.9],
    )
    target_body = p.createMultiBody(
        baseMass=0,
        baseVisualShapeIndex=target_visual,
        basePosition=[0.5, 0.0, 0.5],
    )

    num_joints = p.getNumJoints(robot_id)
    end_effector_index = num_joints - 1
    movable_joints = [
        i for i in range(num_joints)
        if p.getJointInfo(robot_id, i)[2] != p.JOINT_FIXED
    ]

    # Set up camera for rendering frames
    width, height = 640, 480
    view_matrix = p.computeViewMatrixFromYawPitchRoll(
        cameraTargetPosition=[0.2, 0.0, 0.45],
        distance=1.35,
        yaw=45,
        pitch=-25,
        roll=0,
        upAxisIndex=2,
    )
    projection_matrix = p.computeProjectionMatrixFOV(
        fov=60.0,
        aspect=width / height,
        nearVal=0.05,
        farVal=5.0,
    )

    frames = []
    sim_steps = 240
    capture_every = 4  # Capture 60 frames total

    for step in range(sim_steps):
        t = step / sim_steps

        # Smooth circular/helical target trajectory in front of the robot
        target_pos = [
            0.50 + 0.12 * np.cos(2 * np.pi * t),
            0.22 * np.sin(2 * np.pi * t),
            0.52 + 0.10 * np.sin(4 * np.pi * t),
        ]

        # Move the red target sphere to the current target position
        p.resetBasePositionAndOrientation(target_body, target_pos, [0, 0, 0, 1])

        # Compute joint angles via Inverse Kinematics
        joint_positions = p.calculateInverseKinematics(
            bodyUniqueId=robot_id,
            endEffectorLinkIndex=end_effector_index,
            targetPosition=target_pos,
            maxNumIterations=50,
            residualThreshold=1e-4,
        )

        # Apply target joint positions with position control
        p.setJointMotorControlArray(
            bodyUniqueId=robot_id,
            jointIndices=movable_joints,
            controlMode=p.POSITION_CONTROL,
            targetPositions=[joint_positions[i] for i in movable_joints],
            forces=[200.0] * len(movable_joints),
        )

        p.stepSimulation()

        if step % capture_every == 0:
            _, _, rgba, _, _ = p.getCameraImage(
                width=width,
                height=height,
                viewMatrix=view_matrix,
                projectionMatrix=projection_matrix,
                renderer=p.ER_TINY_RENDERER,
            )
            rgb_array = np.reshape(rgba, (height, width, 4))[:, :, :3]
            frames.append(Image.fromarray(rgb_array.astype(np.uint8)))

    p.disconnect(physics_client)

    # Save frames as an animated GIF
    output_path = "ik_simulation.gif"
    frames[0].save(
        output_path,
        save_all=True,
        append_images=frames[1:],
        duration=50,  # milliseconds per frame (~20 fps)
        loop=0,       # 0 = infinite loop
    )
    print(f"Saved GIF to {output_path} ({len(frames)} frames)")


if __name__ == "__main__":
    main()