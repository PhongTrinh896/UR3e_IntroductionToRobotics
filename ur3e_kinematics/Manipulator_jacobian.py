"""Manipulator Jacobian derivation and numerical verification for UR3e."""

import numpy as np

from Forward_kinematics import ROBOT_PARAMS, forward_kinematics


def geometric_jacobian(q, params=ROBOT_PARAMS):
    """Compute J = [J_v; J_w] from joint axes and the end-effector position."""
    T_ee, transforms = forward_kinematics(q, params)
    p_ee = T_ee[:3, 3]
    jacobian = np.zeros((6, 6), dtype=float)

    for i in range(6):
        z_i = transforms[i][:3, 2]
        p_i = transforms[i][:3, 3]
        jacobian[:3, i] = np.cross(z_i, p_ee - p_i)
        jacobian[3:, i] = z_i

    return jacobian


def numerical_jacobian(q, delta=1e-6, params=ROBOT_PARAMS):
    """Estimate J by central finite differences of end-effector position."""
    q = np.asarray(q, dtype=float)
    jacobian_position = np.zeros((3, 6), dtype=float)

    for i in range(6):
        q_plus = q.copy()
        q_minus = q.copy()
        q_plus[i] += delta
        q_minus[i] -= delta

        p_plus = forward_kinematics(q_plus, params)[0][:3, 3]
        p_minus = forward_kinematics(q_minus, params)[0][:3, 3]
        jacobian_position[:, i] = (p_plus - p_minus) / (2.0 * delta)

    return jacobian_position


def analyze_jacobian(q, params=ROBOT_PARAMS):
    """Report geometric/numerical Jacobian agreement and manipulability."""
    q = np.asarray(q, dtype=float)
    J = geometric_jacobian(q, params)
    J_position_numeric = numerical_jacobian(q, params=params)
    J_position_geometric = J[:3, :]

    error = np.linalg.norm(J_position_geometric - J_position_numeric, ord="fro")
    singular_values = np.linalg.svd(J_position_geometric, compute_uv=False)
    rank = np.linalg.matrix_rank(J_position_geometric)
    manipulability = float(np.sqrt(max(0.0, np.linalg.det(J_position_geometric @ J_position_geometric.T))))

    return {
        "jacobian": J,
        "position_error": error,
        "singular_values": singular_values,
        "rank": rank,
        "manipulability": manipulability,
    }


if __name__ == "__main__":
    test_poses = {
        "zero": np.zeros(6),
        "home": np.array([0.0, -np.pi / 2, np.pi / 2, np.pi, -np.pi / 2, 0.0]),
        "random": np.array([0.4, -0.8, 1.1, -0.3, 0.7, 0.2]),
    }

    for name, q in test_poses.items():
        result = analyze_jacobian(q)
        print(f"\n{name}: q={q}")
        print("Geometric position Jacobian:\n", np.array2string(result["jacobian"][:3], precision=6))
        print("Error vs finite difference:", f'{result["position_error"]:.3e}')
        print("Singular values:", np.array2string(result["singular_values"], precision=6))
        print("Rank:", result["rank"])
        print("Manipulability:", f'{result["manipulability"]:.6e}')
