"""Closed-form planar IK for the UR3e first three joints (q1, q2, q3).

This implementation solves the position of frame 3 from the DH model. It is
separate from wrist-frame and 6-DOF orientation IK. The remaining q4-q6 joints
can be selected or solved after supplying the desired wrist orientation.
"""

import numpy as np

from Forward_kinematics import ROBOT_PARAMS, forward_kinematics


def analytical_ik_frame3(target_position, params=ROBOT_PARAMS):
    """Return exact candidates for [q1, q2, q3] for a frame-3 target.

    Uses a two-link planar closed-form solution after folding q1 into the
    radial coordinate:
        r = sqrt(px^2 + py^2)
        h = LB - pz
        cos(q3) = (r^2 + h^2 - a2^2 - a3^2) / (2*a2*a3)
    """
    p = np.asarray(target_position, dtype=float)
    if p.shape != (3,) or not np.all(np.isfinite(p)):
        raise ValueError("target_position must be a finite 3-element vector")

    LB = params["LB"]
    a2 = params["a2"]
    a3 = params["a3"]

    radial = float(np.linalg.norm(p[:2]))
    vertical = LB - p[2]
    cosine_q3 = (radial**2 + vertical**2 - a2**2 - a3**2) / (2.0 * a2 * a3)

    if cosine_q3 < -1.0 - 1e-12 or cosine_q3 > 1.0 + 1e-12:
        return []

    cosine_q3 = np.clip(cosine_q3, -1.0, 1.0)

    candidates = []
    for shoulder_sign in (1.0, -1.0):
        q3_magnitude = np.arccos(cosine_q3)
        q3 = shoulder_sign * q3_magnitude

        q2 = np.arctan2(vertical, radial) - np.arctan2(
            a3 * np.sin(q3), a2 + a3 * np.cos(q3)
        )

        q1 = np.arctan2(p[1], p[0])
        candidate_pair = (q1, q2, q3)

        for elbow_mode in (candidate_pair, (q1 + np.pi, q2, -q3)):
            q1_b, q2_b, q3_b = elbow_mode
            q = np.array([q1_b, q2_b, q3_b, 0.0, 0.0, 0.0])
            _, transforms = forward_kinematics(q, params)
            frame3_position = transforms[3][:3, 3]
            error = np.linalg.norm(frame3_position - p)

            if error < 1e-8:
                candidates.append({
                    "q": q,
                    "q_deg": np.degrees(q),
                    "frame3_position_error": error,
                })

    unique = []
    for candidate in candidates:
        if not any(np.linalg.norm(candidate["q"] - item["q"]) < 1e-8 for item in unique):
            unique.append(candidate)

    return unique


if __name__ == "__main__":
    p_frame3 = np.array([0.4568, 0.0, 0.15185])
    solutions = analytical_ik_frame3(p_frame3)

    print("Target frame-3 position [m]:", p_frame3)
    print("Analytical candidates:", len(solutions))

    for i, solution in enumerate(solutions, 1):
        print(f"\nBranch {i}")
        print("q [rad]:", np.array2string(solution["q"], precision=6))
        print("q [deg]:", np.array2string(solution["q_deg"], precision=3))
        print("FK frame-3 position error [m]:", f'{solution["frame3_position_error"]:.3e}')
