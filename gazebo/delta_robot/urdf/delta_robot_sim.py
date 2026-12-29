import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation


class DeltaRobot:
    """3-DOF Delta robot kinematics (z axis points downward: z <= 0)."""

    def __init__(self, r_base=0.20, r_eff=0.05, l_bicep=0.22, l_forearm=0.45):
        self.r = r_base - r_eff          # Effective radial offset
        self.r_base = r_base
        self.r_eff = r_eff
        self.L1 = l_bicep                # Upper arm length
        self.L2 = l_forearm              # Forearm / parallelogram length
        self.angles_deg = np.array([0.0, 120.0, 240.0])
        self.phi = np.deg2rad(self.angles_deg)

    def _ik_single_arm(self, x, y, z, phi):
        """Return elbow angle theta (rad) for one arm using tangent half-angle."""
        c, s = np.cos(phi), np.sin(phi)
        # Rotate target into arm's local frame
        x_loc = x * c + y * s - self.r
        y_loc = -x * s + y * c
        z_loc = z

        # Constraint: ||P - E(theta)||^2 = L2^2, where E = (L1*cos(theta), 0, -L1*sin(theta))
        # Expanding gives: A * sin(theta) + B * cos(theta) + C = 0
        rem_sq = self.L2**2 - y_loc**2
        if rem_sq < 0:
            return None

        A = -2.0 * z_loc * self.L1
        B = -2.0 * x_loc * self.L1
        C = x_loc**2 + z_loc**2 + self.L1**2 - rem_sq

        denom = np.hypot(A, B)
        if denom < 1e-12:
            return None

        # Solve via Weierstrass substitution t = tan(theta / 2)
        # 2*A*t + (C - B)*t^2 + (C + B) = 0
        a_q = C - B
        b_q = 2.0 * A
        c_q = C + B

        if abs(a_q) < 1e-12:
            if abs(b_q) < 1e-12:
                return None
            t = -c_q / b_q
            return 2.0 * np.arctan(t)

        disc = b_q**2 - 4.0 * a_q * c_q
        if disc < 0:
            return None

        sqrt_disc = np.sqrt(disc)
        candidates = [
            2.0 * np.arctan((-b_q + sqrt_disc) / (2.0 * a_q)),
            2.0 * np.arctan((-b_q - sqrt_disc) / (2.0 * a_q)),
        ]
        # Prefer the elbow-up / outward-leaning branch closest to [-pi/2, pi/2]
        candidates.sort(key=lambda th: abs(np.sin(th + 0.3)))
        return candidates[0]

    def inverse_kinematics(self, x, y, z):
        """Compute (theta1, theta2, theta3) in radians for target (x, y, z)."""
        thetas = []
        for phi in self.phi:
            th = self._ik_single_arm(x, y, z, phi)
            if th is None:
                raise ValueError(f"Target ({x:.3f}, {y:.3f}, {z:.3f}) out of workspace.")
            thetas.append(th)
        return np.array(thetas)

    def forward_kinematics(self, thetas):
        """Trilateration of three spheres centered at elbow joints."""
        elbows = self.elbow_positions(thetas)
        p1, p2, p3 = elbows
        r = self.L2

        ex = (p2 - p1) / np.linalg.norm(p2 - p1)
        i = np.dot(ex, p3 - p1)
        v_ortho = (p3 - p1) - i * ex
        ey = v_ortho / np.linalg.norm(v_ortho)
        ez = np.cross(ex, ey)

        d = np.linalg.norm(p2 - p1)
        j = np.dot(ey, p3 - p1)

        x = r * 0.0  # placeholder
        x = d / 2.0
        y = (i**2 + j**2 - 2 * i * x + r**2 - r**2) / (2.0 * j) if abs(j) > 1e-12 else 0.0
        z_sq = max(r**2 - x**2 - y**2, 0.0)
        z = -np.sqrt(z_sq)  # lower solution (below elbows)

        return p1 + x * ex + y * ey + z * ez

    def elbow_positions(self, thetas):
        """Compute 3D coordinates of the three elbow joints."""
        pts = np.zeros((3, 3))
        for k, (th, phi) in enumerate(zip(thetas, self.phi)):
            rad = self.r + self.L1 * np.cos(th)
            pts[k] = [rad * np.cos(phi), rad * np.sin(phi), -self.L1 * np.sin(th)]
        return pts

    def base_joints(self):
        return np.column_stack([
            self.r * np.cos(self.phi),
            self.r * np.sin(self.phi),
            np.zeros(3),
        ])

    def platform_joints(self, center):
        pts = np.zeros((3, 3))
        for k, phi in enumerate(self.phi):
            pts[k] = [
                center[0] + self.r_eff * np.cos(phi),
                center[1] + self.r_eff * np.sin(phi),
                center[2],
            ]
        return pts


def generate_trajectory(n_points=120):
    """Smooth pick-and-place / cloverleaf-like trajectory in the workspace."""
    t = np.linspace(0, 2 * np.pi, n_points, endpoint=False)
    x = 0.08 * np.cos(t)
    y = 0.08 * np.sin(t)
    z = -0.46 + 0.05 * np.sin(2 * t)
    return np.column_stack([x, y, z])


def main():
    robot = DeltaRobot()
    traj = generate_trajectory(n_points=120)

    # Verify IK + FK round-trip on first point
    q0 = robot.inverse_kinematics(*traj[0])
    p_fk = robot.forward_kinematics(q0)
    print("FK round-trip error (m):", np.linalg.norm(p_fk - traj[0]))

    fig = plt.figure(figsize=(8, 7))
    ax = fig.add_subplot(111, projection="3d")
    ax.set_xlim(-0.35, 0.35)
    ax.set_ylim(-0.35, 0.35)
    ax.set_zlim(-0.70, 0.05)
    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.set_zlabel("Z (m)")
    ax.set_title("3-DOF Delta Robot Simulation")

    # Static trajectory preview
    ax.plot(traj[:, 0], traj[:, 1], traj[:, 2], "--", color="gray", alpha=0.6, label="Path")

    base_pts = robot.base_joints()
    base_loop = np.vstack([base_pts, base_pts[0]])
    ax.plot(base_loop[:, 0], base_loop[:, 1], base_loop[:, 2], "k-", lw=2.5, label="Base")

    bicep_lines = [ax.plot([], [], [], "o-", lw=3, color="tab:blue")[0] for _ in range(3)]
    forearm_lines = [ax.plot([], [], [], "-", lw=2, color="tab:orange")[0] for _ in range(3)]
    plat_line, = ax.plot([], [], [], "s-", lw=2.5, color="tab:green", label="End-Effector")

    def update(frame):
        target = traj[frame]
        q = robot.inverse_kinematics(*target)
        elbows = robot.elbow_positions(q)
        plat = robot.platform_joints(target)
        plat_loop = np.vstack([plat, plat[0]])

        for k in range(3):
            bicep_lines[k].set_data([base_pts[k, 0], elbows[k, 0]], [base_pts[k, 1], elbows[k, 1]])
            bicep_lines[k].set_3d_properties([base_pts[k, 2], elbows[k, 2]])

            forearm_lines[k].set_data([elbows[k, 0], plat[k, 0]], [elbows[k, 1], plat[k, 1]])
            forearm_lines[k].set_3d_properties([elbows[k, 2], plat[k, 2]])

        plat_line.set_data(plat_loop[:, 0], plat_loop[:, 1])
        plat_line.set_3d_properties(plat_loop[:, 2])
        return bicep_lines + forearm_lines + [plat_line]

    anim = FuncAnimation(fig, update, frames=len(traj), interval=30, blit=False)
    ax.legend(loc="upper left")
    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    main()
