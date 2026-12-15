import os
import tempfile
import time
import numpy as np
import pybullet as p
import pybullet_data


def create_fallback_6dof_urdf() -> str:
    """Create a minimal 6-DOF revolute arm URDF if external arm files aren't found."""
    urdf_xml = """<?xml version="1.0"?>
<robot name="six_dof_arm">
  <link name="base_link">
    <inertial><mass value="5.0"/><inertia ixx="0.05" ixy="0" ixz="0" iyy="0.05" iyz="0" izz="0.05"/></inertial>
    <visual><geometry><cylinder length="0.1" radius="0.12"/></geometry><material name="gray"><color rgba="0.4 0.4 0.4 1"/></material></visual>
  </link>
  <link name="link1">
    <inertial><mass value="2.0"/><inertia ixx="0.02" ixy="0" ixz="0" iyy="0.02" iyz="0" izz="0.02"/></inertial>
    <visual><origin xyz="0 0 0.15"/><geometry><cylinder length="0.3" radius="0.05"/></geometry><material name="blue"><color rgba="0.2 0.45 0.8 1"/></material></visual>
  </link>
  <joint name="j1_yaw" type="revolute">
    <parent link="base_link"/><child link="link1"/><origin xyz="0 0 0.05"/><axis xyz="0 0 1"/><limit lower="-3.14" upper="3.14" effort="100" velocity="2.0"/>
  </joint>
  <link name="link2">
    <inertial><mass value="2.0"/><inertia ixx="0.02" ixy="0" ixz="0" iyy="0.02" iyz="0" izz="0.02"/></inertial>
    <visual><origin xyz="0.225 0 0"/><geometry><box size="0.45 0.08 0.08"/></geometry><material name="orange"><color rgba="0.9 0.5 0.15 1"/></material></visual>
  </link>
  <joint name="j2_shoulder" type="revolute">
    <parent link="link1"/><child link="link2"/><origin xyz="0 0 0.30"/><axis xyz="0 1 0"/><limit lower="-2.0" upper="2.0" effort="100" velocity="2.0"/>
  </joint>
  <link name="link3">
    <inertial><mass value="1.5"/><inertia ixx="0.015" ixy="0" ixz="0" iyy="0.015" iyz="0" izz="0.015"/></inertial>
    <visual><origin xyz="0.19 0 0"/><geometry><box size="0.38 0.07 0.07"/></geometry><material name="teal"><color rgba="0.15 0.7 0.65 1"/></material></visual>
  </link>
  <joint name="j3_elbow" type="revolute">
    <parent link="link2"/><child link="link3"/><origin xyz="0.45 0 0"/><axis xyz="0 1 0"/><limit lower="-2.2" upper="2.2" effort="80" velocity="2.0"/>
  </joint>
  <link name="link4">
    <inertial><mass value="0.8"/><inertia ixx="0.008" ixy="0" ixz="0" iyy="0.008" iyz="0" izz="0.008"/></inertial>
    <visual><origin xyz="0.07 0 0"/><geometry><cylinder length="0.14" radius="0.035"/></geometry><material name="purple"><color rgba="0.6 0.35 0.8 1"/></material></visual>
  </link>
  <joint name="j4_forearm_roll" type="revolute">
    <parent link="link3"/><child link="link4"/><origin xyz="0.38 0 0"/><axis xyz="1 0 0"/><limit lower="-3.14" upper="3.14" effort="40" velocity="3.0"/>
  </joint>
  <link name="link5">
    <inertial><mass value="0.6"/><inertia ixx="0.005" ixy="0" ixz="0" iyy="0.005" iyz="0" izz="0.005"/></inertial>
    <visual><origin xyz="0.05 0 0"/><geometry><box size="0.10 0.06 0.06"/></geometry><material name="red"><color rgba="0.85 0.25 0.25 1"/></material></visual>
  </link>
  <joint name="j5_wrist_pitch" type="revolute">
    <parent link="link4"/><child link="link5"/><origin xyz="0.14 0 0"/><axis xyz="0 1 0"/><limit lower="-2.0" upper="2.0" effort="40" velocity="3.0"/>
  </joint>
  <link name="ee_link">
    <inertial><mass value="0.3"/><inertia ixx="0.002" ixy="0" ixz="0" iyy="0.002" iyz="0" izz="0.002"/></inertial>
    <visual><origin xyz="0.04 0 0"/><geometry><cylinder length="0.08" radius="0.025"/></geometry><material name="gold"><color rgba="0.95 0.78 0.2 1"/></material></visual>
  </link>
  <joint name="j6_tool_roll" type="revolute">
    <parent link="link5"/><child link="ee_link"/><origin xyz="0.10 0 0"/><axis xyz="1 0 0"/><limit lower="-3.14" upper="3.14" effort="25" velocity="3.0"/>
  </joint>
</robot>
"""
    fd, path = tempfile.mkstemp(suffix=".urdf")
    with os.fdopen(fd, "w") as f:
        f.write(urdf_xml)
    return path


def get_movable_joints(body_id: int) -> list[int]:
    movable = []
    for j in range(p.getNumJoints(body_id)):
        info = p.getJointInfo(body_id, j)
        if info[2] in (p.JOINT_REVOLUTE, p.JOINT_PRISMATIC):
            movable.append(j)
    return movable


def step_n(steps: int, dt: float = 1.0 / 240.0, sleep_rt: bool = False) -> None:
    for _ in range(steps):
        p.stepSimulation()
        if sleep_rt:
            time.sleep(dt)


def main() -> None:
    # Switch to p.GUI to view interactively; use p.DIRECT for headless runs
    cid = p.connect(p.GUI)
    if cid < 0:
        p.connect(p.DIRECT)

    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.resetSimulation()
    p.setGravity(0.0, 0.0, -9.81)
    dt = 1.0 / 240.0
    p.setTimeStep(dt)

    p.loadURDF("plane.urdf")
    temp_urdf = create_fallback_6dof_urdf()
    robot_id = p.loadURDF(temp_urdf, basePosition=[0.0, 0.0, 0.0], useFixedBase=True)

    dof_indices = get_movable_joints(robot_id)[:6]
    ee_index = dof_indices[-1]
    q_home = np.array([0.0, 0.35, -0.50, 0.0, 0.25, 0.0], dtype=float)
    forces = [120.0] * len(dof_indices)

    # Move to home configuration
    p.setJointMotorControlArray(
        robot_id,
        dof_indices,
        controlMode=p.POSITION_CONTROL,
        targetPositions=q_home.tolist(),
        forces=forces,
    )
    step_n(240)

    # 1. Actuate each DOF independently to verify 6 distinct motions
    for k, j_idx in enumerate(dof_indices):
        q_target = q_home.copy()
        q_target[k] += 0.55
        p.setJointMotorControlArray(
            robot_id,
            dof_indices,
            controlMode=p.POSITION_CONTROL,
            targetPositions=q_target.tolist(),
            forces=forces,
        )
        step_n(120)

        link_state = p.getLinkState(robot_id, ee_index, computeForwardKinematics=True)
        ee_pos = np.round(link_state[4], 3)
        ee_rpy = np.round(p.getEulerFromQuaternion(link_state[5]), 3)
        print(f"After DOF {k + 1} (joint {j_idx}): EE pos={ee_pos} m, RPY={ee_rpy} rad")

        # Return to home
        p.setJointMotorControlArray(
            robot_id,
            dof_indices,
            controlMode=p.POSITION_CONTROL,
            targetPositions=q_home.tolist(),
            forces=forces,
        )
        step_n(120)

    # 2. Drive end-effector to a 6D Cartesian pose via Inverse Kinematics
    desired_pos = [0.35, 0.18, 0.42]
    desired_quat = p.getQuaternionFromEuler([0.2, -0.4, 0.5])
    q_ik = p.calculateInverseKinematics(
        robot_id,
        endEffectorLinkIndex=ee_index,
        targetPosition=desired_pos,
        targetOrientation=desired_quat,
        maxNumIterations=100,
        residualThreshold=1e-4,
    )
    p.setJointMotorControlArray(
        robot_id,
        dof_indices,
        controlMode=p.POSITION_CONTROL,
        targetPositions=list(q_ik[: len(dof_indices)]),
        forces=forces,
    )
    step_n(240)

    final_state = p.getLinkState(robot_id, ee_index, computeForwardKinematics=True)
    print(f"IK target pos={desired_pos}, achieved pos={np.round(final_state[4], 3)}")

    p.disconnect()
    if os.path.exists(temp_urdf):
        os.remove(temp_urdf)


if __name__ == "__main__":
    main() 