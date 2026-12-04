"""
KUKA Forward Kinematics Simulation in PyBullet
Loads kuka_iiwa/model.urdf, computes analytical homogeneous transformation FK
directly from the URDF joint parameters, compares against PyBullet getLinkState(),
draws base/EE frames and a colored trajectory trace, and exports a GIF after simulation.
"""

# ---------------------------------------------------------------------------
# 1. Import libraries
# ---------------------------------------------------------------------------
import math
import os
import time
import xml.etree.ElementTree as ET
import cv2
import numpy as np
from PIL import Image
import pybullet as p
import pybullet_data


# ---------------------------------------------------------------------------
# 2. Initialize PyBullet
# ---------------------------------------------------------------------------
def initialize_pybullet(use_gui: bool = True, gravity: float = -9.81) -> int:
    """Connect to PyBullet (GUI or DIRECT), set search paths, gravity, and camera."""
    mode = p.GUI if use_gui else p.DIRECT
    client_id = p.connect(mode)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.resetSimulation(physicsClientId=client_id)
    p.setGravity(0.0, 0.0, gravity, physicsClientId=client_id)
    p.setTimeStep(1.0 / 240.0, physicsClientId=client_id)

    # Load ground plane
    p.loadURDF("plane.urdf", basePosition=[0.0, 0.0, 0.0], physicsClientId=client_id)

    # Configure camera view and lighting
    p.resetDebugVisualizerCamera(
        cameraDistance=1.65,
        cameraYaw=42.0,
        cameraPitch=-22.0,
        cameraTargetPosition=[0.0, 0.0, 0.55],
        physicsClientId=client_id,
    )
    if use_gui:
        p.configureDebugVisualizer(p.COV_ENABLE_GUI, 0, physicsClientId=client_id)
        p.configureDebugVisualizer(p.COV_ENABLE_SHADOWS, 1, physicsClientId=client_id)

    return client_id


# ---------------------------------------------------------------------------
# 3. Define / load the KUKA robot model
# ---------------------------------------------------------------------------
def parse_kuka_urdf_kinematics(urdf_path: str) -> list[dict]:
    """Extract ordered revolute joint transforms, axes, and limits from the KUKA URDF."""
    tree = ET.parse(urdf_path)
    root = tree.getroot()
    joint_chain = []

    for joint_elem in root.findall("joint"):
        if joint_elem.attrib.get("type") != "revolute":
            continue

        origin_elem = joint_elem.find("origin")
        axis_elem = joint_elem.find("axis")
        limit_elem = joint_elem.find("limit")

        xyz = [float(x) for x in origin_elem.attrib.get("xyz", "0 0 0").split()] if origin_elem is not None else [0.0, 0.0, 0.0]
        rpy = [float(x) for x in origin_elem.attrib.get("rpy", "0 0 0").split()] if origin_elem is not None else [0.0, 0.0, 0.0]
        axis = [float(x) for x in axis_elem.attrib.get("xyz", "0 0 1").split()] if axis_elem is not None else [0.0, 0.0, 1.0]
        lower = float(limit_elem.attrib.get("lower", -3.14159)) if limit_elem is not None else -3.14159
        upper = float(limit_elem.attrib.get("upper", 3.14159)) if limit_elem is not None else 3.14159

        joint_chain.append({
            "name": joint_elem.attrib.get("name", "joint"),
            "child": joint_elem.find("child").attrib["link"],
            "xyz": xyz,
            "rpy": rpy,
            "axis": axis,
            "lower": lower,
            "upper": upper,
        })

    return joint_chain


def load_kuka_robot(client_id: int, urdf_rel_path: str = "kuka_iiwa/model.urdf") -> tuple[int, list[int], int, list[dict]]:
    """Load the KUKA iiwa robot in PyBullet and return robot ID, revolute joint indices, EE link index, and URDF specs."""
    full_urdf_path = os.path.join(pybullet_data.getDataPath(), urdf_rel_path)
    joint_chain = parse_kuka_urdf_kinematics(full_urdf_path)

    robot_id = p.loadURDF(
        urdf_rel_path,
        basePosition=[0.0, 0.0, 0.0],
        baseOrientation=[0.0, 0.0, 0.0, 1.0],
        useFixedBase=True,
        physicsClientId=client_id,
    )

    revolute_indices = []
    num_joints = p.getNumJoints(robot_id, physicsClientId=client_id)
    for j_idx in range(num_joints):
        info = p.getJointInfo(robot_id, j_idx, physicsClientId=client_id)
        if info[2] == p.JOINT_REVOLUTE:
            revolute_indices.append(j_idx)

    ee_link_index = revolute_indices[-1] if revolute_indices else num_joints - 1
    return robot_id, revolute_indices, ee_link_index, joint_chain


# ---------------------------------------------------------------------------
# 4. Define joint configurations
# ---------------------------------------------------------------------------
def define_joint_waypoints(joint_chain: list[dict]) -> list[np.ndarray]:
    """Return key joint configurations clamped safely inside the KUKA URDF limits."""
    dof = len(joint_chain)
    raw_waypoints = [
        [0.00,  0.35,  0.00, -1.10,  0.00,  0.80,  0.00],
        [0.55,  0.50, -0.35, -1.25,  0.45,  0.95, -0.40],
        [1.05,  0.20, -0.60, -1.45,  0.70,  0.60,  0.55],
        [0.15, -0.30,  0.45, -0.95, -0.50,  1.05, -0.65],
        [-0.75, 0.40,  0.50, -1.15, -0.65, -0.75,  0.50],
        [-1.15, 0.15, -0.30, -1.30,  0.40, -0.55, -0.45],
        [0.00,  0.35,  0.00, -1.10,  0.00,  0.80,  0.00],
    ]

    lowers = np.array([j["lower"] + 0.02 for j in joint_chain], dtype=np.float64)
    uppers = np.array([j["upper"] - 0.02 for j in joint_chain], dtype=np.float64)

    clamped_waypoints = []
    for wp in raw_waypoints:
        vec = np.asarray(wp[:dof], dtype=np.float64)
        if vec.size < dof:
            vec = np.pad(vec, (0, dof - vec.size), mode="constant")
        clamped_waypoints.append(np.clip(vec, lowers, uppers))

    return clamped_waypoints


def generate_smooth_trajectory(waypoints: list[np.ndarray], steps_per_segment: int = 28) -> np.ndarray:
    """Interpolate smoothly (cosine ease-in/ease-out) across all joint waypoints."""
    segments = []
    for i in range(len(waypoints) - 1):
        q_start = waypoints[i]
        q_end = waypoints[i + 1]
        for s in range(steps_per_segment):
            t = s / float(steps_per_segment)
            alpha = 0.5 * (1.0 - math.cos(math.pi * t))
            segments.append((1.0 - alpha) * q_start + alpha * q_end)
    segments.append(waypoints[-1].copy())
    return np.array(segments, dtype=np.float64)


# ---------------------------------------------------------------------------
# 5. Implement forward kinematics
# ---------------------------------------------------------------------------
def rot_x(theta: float) -> np.ndarray:
    """3x3 rotation matrix around X axis."""
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]], dtype=np.float64)


def rot_y(theta: float) -> np.ndarray:
    """3x3 rotation matrix around Y axis."""
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], dtype=np.float64)


def rot_z(theta: float) -> np.ndarray:
    """3x3 rotation matrix around Z axis."""
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def rpy_to_rot(rpy: list[float]) -> np.ndarray:
    """Convert URDF roll-pitch-yaw (fixed XYZ) to a 3x3 rotation matrix."""
    roll, pitch, yaw = rpy
    return rot_z(yaw) @ rot_y(pitch) @ rot_x(roll)


def rot_around_axis(axis: list[float], angle: float) -> np.ndarray:
    """Rodrigues rotation matrix around a unit/general axis vector by angle (radians)."""
    u = np.asarray(axis, dtype=np.float64)
    norm = np.linalg.norm(u)
    if norm < 1e-12:
        return np.eye(3, dtype=np.float64)
    u = u / norm
    ux, uy, uz = u
    c, s = math.cos(angle), math.sin(angle)
    v = 1.0 - c
    return np.array([
        [c + ux * ux * v, ux * uy * v - uz * s, ux * uz * v + uy * s],
        [uy * ux * v + uz * s, c + uy * uy * v, uy * uz * v - ux * s],
        [uz * ux * v - uy * s, uz * uy * v + ux * s, c + uz * uz * v],
    ], dtype=np.float64)


def make_transform(rot: np.ndarray, xyz: list[float]) -> np.ndarray:
    """Assemble a 4x4 homogeneous transformation matrix."""
    mat = np.eye(4, dtype=np.float64)
    mat[:3, :3] = rot
    mat[:3, 3] = np.asarray(xyz, dtype=np.float64)
    return mat


def rot_to_quaternion_xyzw(rot: np.ndarray) -> np.ndarray:
    """Convert a 3x3 rotation matrix to [x, y, z, w] quaternion."""
    trace = np.trace(rot)
    if trace > 0.0:
        s = 2.0 * math.sqrt(trace + 1.0)
        w = 0.25 * s
        x = (rot[2, 1] - rot[1, 2]) / s
        y = (rot[0, 2] - rot[2, 0]) / s
        z = (rot[1, 0] - rot[0, 1]) / s
    elif rot[0, 0] > rot[1, 1] and rot[0, 0] > rot[2, 2]:
        s = 2.0 * math.sqrt(1.0 + rot[0, 0] - rot[1, 1] - rot[2, 2])
        w = (rot[2, 1] - rot[1, 2]) / s
        x = 0.25 * s
        y = (rot[0, 1] + rot[1, 0]) / s
        z = (rot[0, 2] + rot[2, 0]) / s
    elif rot[1, 1] > rot[2, 2]:
        s = 2.0 * math.sqrt(1.0 + rot[1, 1] - rot[0, 0] - rot[2, 2])
        w = (rot[0, 2] - rot[2, 0]) / s
        x = (rot[0, 1] + rot[1, 0]) / s
        y = 0.25 * s
        z = (rot[1, 2] + rot[2, 1]) / s
    else:
        s = 2.0 * math.sqrt(1.0 + rot[2, 2] - rot[0, 0] - rot[1, 1])
        w = (rot[1, 0] - rot[0, 1]) / s
        x = (rot[0, 2] + rot[2, 0]) / s
        y = (rot[1, 2] + rot[2, 1]) / s
        z = 0.25 * s
    q = np.array([x, y, z, w], dtype=np.float64)
    return q / np.linalg.norm(q)


def rot_to_euler_rpy(rot: np.ndarray) -> np.ndarray:
    """Extract roll, pitch, yaw (radians) from a 3x3 rotation matrix."""
    pitch = math.asin(max(-1.0, min(1.0, -rot[2, 0])))
    if abs(math.cos(pitch)) > 1e-6:
        roll = math.atan2(rot[2, 1], rot[2, 2])
        yaw = math.atan2(rot[1, 0], rot[0, 0])
    else:
        roll = math.atan2(-rot[1, 2], rot[1, 1])
        yaw = 0.0
    return np.array([roll, pitch, yaw], dtype=np.float64)


def compute_analytical_fk(q: np.ndarray, joint_chain: list[dict]) -> dict:
    """
    Compute 4x4 homogeneous transform T_0_EE for joint angles q across KUKA revolute joints.
    Returns T, pos [x, y, z], euler_rpy, and quat_xyzw.
    """
    t_total = np.eye(4, dtype=np.float64)
    for idx, j_spec in enumerate(joint_chain):
        t_origin = make_transform(rpy_to_rot(j_spec["rpy"]), j_spec["xyz"])
        t_joint = make_transform(rot_around_axis(j_spec["axis"], float(q[idx])), [0.0, 0.0, 0.0])
        t_total = t_total @ t_origin @ t_joint

    pos = t_total[:3, 3].copy()
    rot_ee = t_total[:3, :3].copy()
    return {
        "T": t_total,
        "pos": pos,
        "euler_rpy": rot_to_euler_rpy(rot_ee),
        "quat_xyzw": rot_to_quaternion_xyzw(rot_ee),
    }


# ---------------------------------------------------------------------------
# 6. Control and animate the robot
# ---------------------------------------------------------------------------
def apply_joint_configuration(
    client_id: int, robot_id: int, joint_indices: list[int], q: np.ndarray, substeps: int = 8
) -> None:
    """Apply joint angles to the KUKA robot and step the simulation."""
    for j_idx, angle in zip(joint_indices, q):
        p.resetJointState(
            robot_id,
            j_idx,
            targetValue=float(angle),
            targetVelocity=0.0,
            physicsClientId=client_id,
        )
        p.setJointMotorControl2(
            robot_id,
            j_idx,
            controlMode=p.POSITION_CONTROL,
            targetPosition=float(angle),
            force=200.0,
            physicsClientId=client_id,
        )
    for _ in range(substeps):
        p.stepSimulation(physicsClientId=client_id)


def draw_frame_axes(
    client_id: int, origin: np.ndarray, rot: np.ndarray, length: float = 0.14, line_width: float = 2.5
) -> list[int]:
    """Draw 3D X (red), Y (green), Z (blue) coordinate frame axes."""
    axes = rot * length
    return [
        p.addUserDebugLine(origin.tolist(), (origin + axes[:, 0]).tolist(), [1, 0, 0], line_width, lifeTime=0.15, physicsClientId=client_id),
        p.addUserDebugLine(origin.tolist(), (origin + axes[:, 1]).tolist(), [0, 1, 0], line_width, lifeTime=0.15, physicsClientId=client_id),
        p.addUserDebugLine(origin.tolist(), (origin + axes[:, 2]).tolist(), [0, 0, 1], line_width, lifeTime=0.15, physicsClientId=client_id),
    ]


# ---------------------------------------------------------------------------
# 7. Calculate and display end-effector position and orientation
# ---------------------------------------------------------------------------
def evaluate_and_compare_poses(
    client_id: int, robot_id: int, ee_link_index: int, q: np.ndarray, joint_chain: list[dict]
) -> dict:
    """Compute analytical FK and compare with PyBullet's getLinkState() pose."""
    fk = compute_analytical_fk(q, joint_chain)
    link_state = p.getLinkState(
        robot_id, ee_link_index, computeForwardKinematics=True, physicsClientId=client_id
    )
    pb_pos = np.array(link_state[4], dtype=np.float64)
    pb_quat = np.array(link_state[5], dtype=np.float64)
    pb_euler = np.array(p.getEulerFromQuaternion(pb_quat.tolist()), dtype=np.float64)
    pb_rot = np.array(p.getMatrixFromQuaternion(pb_quat.tolist()), dtype=np.float64).reshape(3, 3)

    pos_err = float(np.linalg.norm(fk["pos"] - pb_pos))
    quat_err = float(min(np.linalg.norm(fk["quat_xyzw"] - pb_quat), np.linalg.norm(fk["quat_xyzw"] + pb_quat)))

    return {
        "fk_pos": fk["pos"],
        "fk_euler": fk["euler_rpy"],
        "fk_quat": fk["quat_xyzw"],
        "T": fk["T"],
        "pb_pos": pb_pos,
        "pb_euler": pb_euler,
        "pb_quat": pb_quat,
        "pb_rot": pb_rot,
        "pos_err": pos_err,
        "quat_err": quat_err,
    }


def print_pose_summary(step_idx: int, q: np.ndarray, comparison: dict) -> None:
    """Print joint angles, analytical FK, PyBullet FK, and position error."""
    q_deg_str = ", ".join(f"{val:5.1f}" for val in np.degrees(q))
    fp = comparison["fk_pos"]
    pp = comparison["pb_pos"]
    print(
        f"[Step {step_idx:03d}] q(deg)=[{q_deg_str}] | "
        f"FK_xyz=({fp[0]:+.3f},{fp[1]:+.3f},{fp[2]:+.3f}) | "
        f"PB_xyz=({pp[0]:+.3f},{pp[1]:+.3f},{pp[2]:+.3f}) | "
        f"pos_err={comparison['pos_err']:.2e} m"
    )


# ---------------------------------------------------------------------------
# 8. Record simulation frames (buffered during run, saved as GIF after run)
# ---------------------------------------------------------------------------
def capture_annotated_frame(
    client_id: int,
    q: np.ndarray,
    comparison: dict,
    width: int = 960,
    height: int = 540,
    use_gui: bool = True,
) -> np.ndarray:
    """Capture RGBA frame via getCameraImage(), convert to BGR, and draw live telemetry HUD."""
    view_matrix = p.computeViewMatrixFromYawPitchRoll(
        cameraTargetPosition=[0.0, 0.0, 0.55],
        distance=1.65,
        yaw=42.0,
        pitch=-22.0,
        roll=0.0,
        upAxisIndex=2,
    )
    proj_matrix = p.computeProjectionMatrixFOV(
        fov=55.0,
        aspect=width / float(height),
        nearVal=0.05,
        farVal=10.0,
    )
    renderer = p.ER_BULLET_HARDWARE_OPENGL if use_gui else p.ER_TINY_RENDERER
    _, _, rgba, _, _ = p.getCameraImage(
        width=width,
        height=height,
        viewMatrix=view_matrix,
        projectionMatrix=proj_matrix,
        renderer=renderer,
        physicsClientId=client_id,
    )
    rgba_np = np.reshape(np.array(rgba, dtype=np.uint8), (height, width, 4))
    bgr = cv2.cvtColor(rgba_np, cv2.COLOR_RGBA2BGR)

    overlay = bgr.copy()
    cv2.rectangle(overlay, (14, 14), (565, 148), (20, 24, 30), -1)
    cv2.addWeighted(overlay, 0.72, bgr, 0.28, 0, bgr)

    q_deg_str = ", ".join(f"{val:5.1f}" for val in np.degrees(q))
    pos = comparison["fk_pos"]
    rpy_deg = np.degrees(comparison["fk_euler"])

    lines = [
        "KUKA FORWARD KINEMATICS (PYBULLET -> GIF)",
        f"q (deg): [{q_deg_str}]",
        f"EE Pos (m):   X={pos[0]:+.3f},  Y={pos[1]:+.3f},  Z={pos[2]:+.3f}",
        f"EE RPY (deg): R={rpy_deg[0]:+6.1f}, P={rpy_deg[1]:+6.1f}, Y={rpy_deg[2]:+6.1f}",
    ]
    for i, text in enumerate(lines):
        scale = 0.52 if i == 0 else 0.44
        color = (90, 235, 255) if i == 0 else (240, 244, 248)
        cv2.putText(bgr, text, (24, 36 + i * 26), cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)

    return bgr


# ---------------------------------------------------------------------------
# 9. Export the GIF animation (after simulation completes)
# ---------------------------------------------------------------------------
def save_frames_to_gif(
    frames_bgr: list[np.ndarray],
    output_path: str = "robot_forward_kinematics.gif",
    fps: float = 20.0,
    loop: int = 0,
) -> str:
    """Convert buffered BGR frames to RGB PIL images and save an animated GIF after simulation."""
    if not frames_bgr:
        raise ValueError("No frames captured to save into GIF.")

    out_dir = os.path.dirname(os.path.abspath(output_path))
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)

    pil_frames = [
        Image.fromarray(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)).quantize(colors=256, method=Image.Quantize.FASTOCTREE)
        for frame in frames_bgr
    ]
    duration_ms = max(10, int(round(1000.0 / fps)))

    pil_frames[0].save(
        output_path,
        save_all=True,
        append_images=pil_frames[1:],
        duration=duration_ms,
        loop=loop,
        optimize=False,
    )
    return os.path.abspath(output_path)


# ---------------------------------------------------------------------------
# 10. Disconnect PyBullet
# ---------------------------------------------------------------------------
def run_simulation(output_gif: str = "robot_forward_kinematics.gif", use_gui: bool = True) -> str:
    """Run the KUKA forward kinematics simulation, disconnect PyBullet, and save the GIF."""
    width, height, gif_fps = 960, 540, 20.0
    client_id = initialize_pybullet(use_gui=use_gui)
    recorded_frames: list[np.ndarray] = []
    prev_ee_pos = None

    try:
        robot_id, joint_indices, ee_link_index, joint_chain = load_kuka_robot(client_id)
        waypoints = define_joint_waypoints(joint_chain)
        trajectory = generate_smooth_trajectory(waypoints, steps_per_segment=28)

        # Draw persistent base coordinate frame at [0, 0, 0]
        base_axes = np.eye(3) * 0.18
        p.addUserDebugLine([0, 0, 0], base_axes[:, 0].tolist(), [1, 0, 0], 3.0, physicsClientId=client_id)
        p.addUserDebugLine([0, 0, 0], base_axes[:, 1].tolist(), [0, 1, 0], 3.0, physicsClientId=client_id)
        p.addUserDebugLine([0, 0, 0], base_axes[:, 2].tolist(), [0, 0, 1], 3.0, physicsClientId=client_id)

        for step_idx, q in enumerate(trajectory):
            apply_joint_configuration(client_id, robot_id, joint_indices, q, substeps=8)
            comparison = evaluate_and_compare_poses(client_id, robot_id, ee_link_index, q, joint_chain)

            # Draw end-effector coordinate frame
            draw_frame_axes(client_id, comparison["pb_pos"], comparison["pb_rot"], length=0.14, line_width=2.5)

            # Draw colored trajectory trace of the end effector
            curr_ee_pos = comparison["pb_pos"]
            if prev_ee_pos is not None:
                hue_t = step_idx / max(1, len(trajectory) - 1)
                trace_color = [1.0 - hue_t, 0.35 + 0.5 * math.sin(math.pi * hue_t), hue_t]
                p.addUserDebugLine(
                    prev_ee_pos.tolist(),
                    curr_ee_pos.tolist(),
                    trace_color,
                    lineWidth=3.0,
                    physicsClientId=client_id,
                )
            prev_ee_pos = curr_ee_pos.copy()

            if step_idx % 14 == 0 or step_idx == len(trajectory) - 1:
                print_pose_summary(step_idx, q, comparison)

            frame_bgr = capture_annotated_frame(
                client_id, q, comparison, width=width, height=height, use_gui=use_gui
            )
            recorded_frames.append(frame_bgr)

            if use_gui:
                time.sleep(0.005)

    finally:
        if p.isConnected(client_id):
            p.disconnect(client_id)

    saved_path = save_frames_to_gif(
        recorded_frames,
        output_path=output_gif,
        fps=gif_fps,
        loop=0,
    )
    print(f"Simulation finished. Saved {len(recorded_frames)} frames to: {saved_path}")
    return saved_path


if __name__ == "__main__":
    # Set use_gui=False for headless environments without an X11 display
    run_simulation(output_gif="robot_forward_kinematics.gif", use_gui=True)