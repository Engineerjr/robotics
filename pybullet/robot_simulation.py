"""Simulate the UR3e model in PyBullet with six-axis inverse-kinematics control."""

import argparse
import math
import re
import tempfile
import time
from pathlib import Path

import pybullet as p
import pybullet_data


TIME_STEP = 1.0 / 240.0
DEFAULT_URDF = Path.home() / "ur3_ws/pybullet_models/ur3e.urdf"
DEFAULT_MESH_ROOT = Path("/opt/ros/lyrical/share/ur_description")
JOINT_NAMES = (
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
)
END_EFFECTOR_LINK = "tool0"
PACKAGE_URI_PREFIX = "package://ur_description/"


def make_pybullet_compatible_urdf(urdf_path: Path, mesh_root: Path) -> str:
    """Rewrite ROS package mesh URIs for PyBullet's URDF loader."""
    urdf_text = urdf_path.read_text(encoding="utf-8")
    mesh_references = re.findall(
        r"""filename=["']package://ur_description/([^"']+)["']""",
        urdf_text,
    )
    missing_meshes = [
        str(mesh_root / mesh_reference)
        for mesh_reference in mesh_references
        if not (mesh_root / mesh_reference).is_file()
    ]
    if missing_meshes:
        raise FileNotFoundError(
            "UR3e mesh files were not found: " + ", ".join(missing_meshes)
        )

    compatible_text = urdf_text.replace(
        PACKAGE_URI_PREFIX,
        f"{mesh_root.resolve()}/",
    )
    if "package://" in compatible_text:
        raise ValueError(
            "URDF contains package URIs other than package://ur_description/"
        )

    return compatible_text


def find_robot_joints(body_id: int, client_id: int) -> tuple[list[int], int, list[tuple]]:
    joint_info = [
        p.getJointInfo(body_id, joint_index, physicsClientId=client_id)
        for joint_index in range(p.getNumJoints(body_id, physicsClientId=client_id))
    ]
    joints_by_name = {info[1].decode("utf-8"): info for info in joint_info}
    missing_joints = [name for name in JOINT_NAMES if name not in joints_by_name]
    if missing_joints:
        raise RuntimeError(f"URDF is missing expected UR3e joints: {missing_joints}")

    arm_joints = [joints_by_name[name] for name in JOINT_NAMES]
    if any(info[2] not in (p.JOINT_REVOLUTE, p.JOINT_PRISMATIC) for info in arm_joints):
        raise RuntimeError("All six UR3e arm joints must be movable")

    end_effector = next(
        (info[0] for info in joint_info if info[12].decode("utf-8") == END_EFFECTOR_LINK),
        None,
    )
    if end_effector is None:
        raise RuntimeError(f"URDF has no {END_EFFECTOR_LINK!r} end-effector link")
    return [info[0] for info in arm_joints], end_effector, arm_joints


def run_simulation(urdf_path: Path, mesh_root: Path, gui: bool, steps: int) -> None:
    if not urdf_path.is_file():
        raise FileNotFoundError(f"URDF file does not exist: {urdf_path}")
    compatible_urdf = make_pybullet_compatible_urdf(urdf_path, mesh_root)
    client_id = p.connect(p.GUI if gui else p.DIRECT)
    if client_id < 0:
        raise RuntimeError("Could not connect to the PyBullet physics server")

    try:
        p.setAdditionalSearchPath(pybullet_data.getDataPath(), physicsClientId=client_id)
        p.setGravity(0, 0, -9.81, physicsClientId=client_id)
        p.setTimeStep(TIME_STEP, physicsClientId=client_id)
        p.loadURDF("plane.urdf", physicsClientId=client_id)
        if gui:
            p.resetDebugVisualizerCamera(
                cameraDistance=1.2,
                cameraYaw=45,
                cameraPitch=-30,
                cameraTargetPosition=[0.25, 0, 0.25],
                physicsClientId=client_id,
            )

        # PyBullet reads mesh files while loading the URDF, so the rewritten copy
        # only needs to exist until loadURDF returns.
        with tempfile.TemporaryDirectory() as temp_dir:
            load_path = Path(temp_dir) / urdf_path.name
            load_path.write_text(compatible_urdf, encoding="utf-8")
            arm_id = p.loadURDF(
                str(load_path),
                basePosition=[0, 0, 0],
                useFixedBase=True,
                physicsClientId=client_id,
            )

        joint_indices, end_effector, arm_joints = find_robot_joints(arm_id, client_id)
        lower_limits = []
        upper_limits = []
        for info in arm_joints:
            lower, upper = info[8], info[9]
            if upper <= lower:
                lower, upper = -2 * math.pi, 2 * math.pi
            lower_limits.append(lower)
            upper_limits.append(upper)
        joint_ranges = [upper - lower for lower, upper in zip(lower_limits, upper_limits)]
        rest_poses = [0.0] * len(joint_indices)

        for step in range(steps):
            phase = 2 * math.pi * step / steps
            target_position = [
                0.28 + 0.03 * math.cos(phase),
                0.03 * math.sin(phase),
                0.28 + 0.015 * math.sin(2 * phase),
            ]
            target_orientation = p.getQuaternionFromEuler(
                [0.05 * math.sin(phase), 0.05 * math.cos(phase), 0.05 * math.sin(phase)]
            )
            joint_targets = p.calculateInverseKinematics(
                arm_id,
                end_effector,
                targetPosition=target_position,
                targetOrientation=target_orientation,
                lowerLimits=lower_limits,
                upperLimits=upper_limits,
                jointRanges=joint_ranges,
                restPoses=rest_poses,
                maxNumIterations=100,
                residualThreshold=1e-4,
                physicsClientId=client_id,
            )
            rest_poses = list(joint_targets[: len(joint_indices)])
            p.setJointMotorControlArray(
                arm_id,
                joint_indices,
                p.POSITION_CONTROL,
                targetPositions=joint_targets[: len(joint_indices)],
                forces=[max(info[10], 100.0) for info in arm_joints],
                physicsClientId=client_id,
            )
            p.stepSimulation(physicsClientId=client_id)
            if gui:
                time.sleep(TIME_STEP)

        for _ in range(240):
            p.stepSimulation(physicsClientId=client_id)
            if gui:
                time.sleep(TIME_STEP)

        link_state = p.getLinkState(
            arm_id,
            end_effector,
            computeForwardKinematics=True,
            physicsClientId=client_id,
        )
        actual_position = [round(value, 3) for value in link_state[4]]
        actual_orientation = [
            round(value, 3) for value in p.getEulerFromQuaternion(link_state[5])
        ]
        print(f"End-effector position: {actual_position} m")
        print(f"End-effector orientation (roll, pitch, yaw): {actual_orientation} rad")
    finally:
        p.disconnect(physicsClientId=client_id)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--urdf", type=Path, default=DEFAULT_URDF, help="UR3e URDF file")
    parser.add_argument(
        "--mesh-root",
        type=Path,
        default=DEFAULT_MESH_ROOT,
        help="ur_description package directory containing meshes/",
    )
    parser.add_argument(
        "--headless",
        action="store_true",
        help="run without opening a PyBullet GUI window",
    )
    parser.add_argument(
        "--steps",
        type=int,
        default=2400,
        help="number of simulation steps (default: 2400)",
    )
    args = parser.parse_args()
    if args.steps < 1:
        parser.error("--steps must be positive")
    run_simulation(
        urdf_path=args.urdf,
        mesh_root=args.mesh_root,
        gui=not args.headless,
        steps=args.steps,
    )


if __name__ == "__main__":
    main()
