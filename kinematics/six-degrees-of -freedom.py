import numpy as np

try:
    import matplotlib.pyplot as plt
    HAS_MPL = True
except ImportError:
    HAS_MPL = False


def dh_transform(a: float, alpha: float, d: float, theta: float) -> np.ndarray:
    """Standard Denavit-Hartenberg homogeneous transformation matrix."""
    ct, st = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)
    return np.array([
        [ct, -st * ca,  st * sa, a * ct],
        [st,  ct * ca, -ct * sa, a * st],
        [0.0,     sa,      ca,      d],
        [0.0,    0.0,     0.0,    1.0],
    ], dtype=float)


def forward_kinematics(q: np.ndarray, link_lengths: tuple[float, float, float, float] = (0.30, 0.35, 0.30, 0.12)):
    """
    Compute transforms for a 6-DOF serial arm (3-DOF positioning + 3-DOF spherical wrist).
    Returns list of transforms [T_0_0, T_0_1, ..., T_0_6].
    """
    L1, L2, L3, L6 = link_lengths
    # (a, alpha, d, theta_offset)
    dh_table = [
        (0.0,       np.pi / 2, L1,  0.0),
        (L2,        0.0,       0.0, 0.0),
        (0.0,       np.pi / 2, 0.0, 0.0),
        (0.0,      -np.pi / 2, L3,  0.0),
        (0.0,       np.pi / 2, 0.0, 0.0),
        (0.0,       0.0,       L6,  0.0),
    ]

    transforms = [np.eye(4)]
    T_curr = np.eye(4)
    for i, (a, alpha, d, offset) in enumerate(dh_table):
        T_curr = T_curr @ dh_transform(a, alpha, d, q[i] + offset)
        transforms.append(T_curr.copy())
    return transforms


def rotm_to_rpy(R: np.ndarray) -> np.ndarray:
    """Extract roll (X), pitch (Y), yaw (Z) in radians from rotation matrix R."""
    pitch = np.arcsin(np.clip(-R[2, 0], -1.0, 1.0))
    if np.abs(np.cos(pitch)) > 1e-6:
        roll = np.arctan2(R[2, 1], R[2, 2])
        yaw = np.arctan2(R[1, 0], R[0, 0])
    else:
        roll = np.arctan2(-R[1, 2], R[1, 1])
        yaw = 0.0
    return np.array([roll, pitch, yaw])


def geometric_jacobian(q: np.ndarray, eps: float = 1e-7) -> np.ndarray:
    """Compute 6x6 geometric Jacobian J(q) relating q_dot to [v_x, v_y, v_z, w_x, w_y, w_z]^T."""
    J = np.zeros((6, 6))
    T0 = forward_kinematics(q)[-1]
    p0 = T0[:3, 3]
    R0 = T0[:3, :3]

    for j in range(6):
        q_pert = q.copy()
        q_pert[j] += eps
        Tj = forward_kinematics(q_pert)[-1]
        pj = Tj[:3, 3]
        Rj = Tj[:3, :3]

        # Linear velocity column
        J[:3, j] = (pj - p0) / eps

        # Angular velocity column from dR * R^T skew-symmetric matrix
        dR_skew = ((Rj - R0) / eps) @ R0.T
        w_j = np.array([
            dR_skew[2, 1] - dR_skew[1, 2],
            dR_skew[0, 2] - dR_skew[2, 0],
            dR_skew[1, 0] - dR_skew[0, 1],
        ]) * 0.5
        J[3:, j] = w_j
    return J


def prove_six_dof(q_nom: np.ndarray, delta: float = 1e-3):
    """
    Demonstrate 6-DOF mobility and full-rank Jacobian at a non-singular configuration.
    """
    T_nom = forward_kinematics(q_nom)[-1]
    p_nom = T_nom[:3, 3]
    rpy_nom = rotm_to_rpy(T_nom[:3, :3])
    J = geometric_jacobian(q_nom)
    rank = np.linalg.matrix_rank(J, tol=1e-6)
    cond = np.linalg.cond(J)

    print(f"Nominal joints (rad): {np.round(q_nom, 4)}")
    print(f"Nominal XYZ (m):      {np.round(p_nom, 4)}")
    print(f"Nominal RPY (rad):    {np.round(rpy_nom, 4)}")
    print(f"Jacobian rank:        {rank} / 6  (cond = {cond:.2f})\n")

    print("Single-joint perturbation response (dq_i = +1e-3 rad):")
    print("Joint |     dX (mm)     |     dY (mm)     |     dZ (mm)     | dRoll (mrad) | dPitch (mrad) | dYaw (mrad)")
    print("-" * 104)

    for i in range(6):
        q_i = q_nom.copy()
        q_i[i] += delta
        T_i = forward_kinematics(q_i)[-1]
        dp_mm = (T_i[:3, 3] - p_nom) * 1e3
        drpy_mrad = (rotm_to_rpy(T_i[:3, :3]) - rpy_nom) * 1e3
        print(
            f"  q{i+1}  | "
            f"{dp_mm[0]:+15.4f} | {dp_mm[1]:+15.4f} | {dp_mm[2]:+15.4f} | "
            f"{drpy_mrad[0]:+12.4f} | {drpy_mrad[1]:+13.4f} | {drpy_mrad[2]:+11.4f}"
        )


def plot_arm(q: np.ndarray, title: str = "6-DOF Serial Manipulator Pose"):
    if not HAS_MPL:
        print("Matplotlib not installed; skipping 3D plot.")
        return
    transforms = forward_kinematics(q)
    pts = np.array([T[:3, 3] for T in transforms])

    fig = plt.figure(figsize=(7, 6))
    ax = fig.add_subplot(111, projection="3d")
    ax.plot(pts[:, 0], pts[:, 1], pts[:, 2], "-o", linewidth=2.5, markersize=6, label="Links & Joints")
    ax.scatter(pts[0, 0], pts[0, 1], pts[0, 2], s=80, c="black", label="Base {0}")
    ax.scatter(pts[-1, 0], pts[-1, 1], pts[-1, 2], s=80, c="crimson", label="End-Effector {6}")

    # Draw end-effector triad
    R_ee = transforms[-1][:3, :3]
    p_ee = transforms[-1][:3, 3]
    axis_len = 0.10
    for idx, (color, label) in enumerate(zip(["r", "g", "b"], ["X", "Y", "Z"])):
        vec = R_ee[:, idx] * axis_len
        ax.quiver(p_ee[0], p_ee[1], p_ee[2], vec[0], vec[1], vec[2], color=color, length=1.0)

    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.set_zlabel("Z (m)")
    ax.set_title(title)
    ax.legend()
    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    # Non-singular configuration (q5 != 0 avoids spherical wrist lock)
    q_active = np.array([0.35, -0.55, 0.70, 0.40, -0.65, 0.50])
    prove_six_dof(q_active)
    plot_arm(q_active, "6-DOF Arm in Non-Singular Pose")