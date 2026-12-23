# Universal Robots UR3e Description (MJCF)

Requirement: MuJoCo 2.3.3 or newer.

## Overview

This package contains a UR3e robot model in MJCF (MuJoCo XML), built from the original Universal Robots URDF model. Its main purpose is to provide a 6-DOF robot model for kinematics testing, simulation and inverse kinematics (IK) in MuJoCo.

The project has two main parts:
- `ur3e_robot_description/`: the robot model and visualization tool.
- `ur3e_kinematics/`: scripts for forward kinematics, inverse kinematics and accuracy checks against MuJoCo.

## Project structure

```text
UR3e_IntroductionToRobotics/
├── ur3e_robot_description/
│   ├── ur3e.xml                  # UR3e model for MuJoCo
│   ├── view.py                   # Opens the viewer to inspect the robot
│   ├── assets/                   # Meshes and geometry resources
│   ├── LICENSE.txt               # License
│   └── README.md                 # Model documentation
│
├── ur3e_kinematics/
│   ├── Forward_kinematics.py     # Forward kinematics + Jacobian
│   ├── Inverse_kinematics.py     # IK with Newton-Raphson and DLS
│   ├── Inverse_kinematics_mjc.py # Runs IK in the MuJoCo viewer
│   ├── Analytical_ik.py          # Analytical IK for q1-q3
│   ├── Manipulator_jacobian.py   # Jacobian and singularity checks
│   ├── simulation_check.py       # Compares FK with MuJoCo
│   ├── IK_testings/
│   │   └── validate_IK_mjc.py    # IK accuracy test on multiple poses
│   └── __pycache__/              # Python cache (auto-generated)
│
├── .gitignore                    # Files ignored by Git
└── README.md                     # This file
```

## Files and scripts

### 1) `ur3e.xml`
The MuJoCo XML model of the UR3e. It contains:
- the joint and link structure,
- the mesh/geometry of each link,
- joint actuators,
- the home pose keyframe,
- the `attachment_site` site that defines the end-effector pose.

It is the main source for loading the robot in simulation, IK and kinematics checks.

### 2) `view.py`
Opens the MuJoCo viewer to display the robot in 3D. It:
- loads `ur3e.xml`,
- changes the working directory to the XML folder so mesh paths resolve correctly,
- creates `MjModel` and `MjData`,
- runs the passive viewer, sets the camera and steps the simulation.

Useful for debugging geometry and visual checks.

### 3) `assets/`
Mesh and visual resources referenced by the XML file. Missing or wrong paths will prevent the robot from displaying correctly.

### 4) `Forward_kinematics.py`
The main forward kinematics file. It:
- defines the DH parameters (`ROBOT_PARAMS`),
- builds the DH table from the joint angles `q = [q1, q2, q3, q4, q5, q6]`,
- computes the homogeneous matrices `A_i` and `T_0_i`,
- multiplies them to obtain `T_0_6` (base to end-effector),
- computes the geometric Jacobian `J(q)` from the joint axes and positions,
- prints each transformation matrix for debugging.

The other scripts use it to get the end-effector position and orientation and to solve IK.

### 5) `Inverse_kinematics.py`
The main IK module. Main functions:
- `inverse_kinematics_newton_raphson(...)`: IK with Newton-Raphson.
- `inverse_kinematics_dls(...)`: IK with Damped Least Squares (DLS).
- `compute_orientation_error(...)`: orientation error between two rotation matrices.
- `inverse_kinematics_pose_dls(...)`: 6-DOF position and orientation IK with a soft orientation weight.

### 6) `Inverse_kinematics_mjc.py`
Runs IK on the MuJoCo model. It:
- loads `ur3e.xml`,
- defines point-to-point waypoints,
- uses `inverse_kinematics_pose_dls` to find the joint angles for each target,
- interpolates between poses for smooth motion,
- updates `data.qpos` and renders in the viewer.

### 7) `simulation_check.py`
Checks the forward kinematics against MuJoCo. It:
- loads the MuJoCo model,
- tests several special poses and 20 random poses,
- computes the end-effector pose with our own FK,
- reads the pose from MuJoCo,
- compares position and rotation errors,
- reports the mean and maximum errors.

It confirms whether the DH table and transformation matrices match the MuJoCo model.

### 8) `IK_testings/validate_IK_mjc.py`
Tests IK on random poses. It:
- generates 20 random joint configurations,
- takes the target pose from MuJoCo,
- solves IK from a nearby initial pose,
- compares the end-effector position after IK with the target,
- reports the number of successes and the mean and maximum position errors.

## Jacobian and inverse kinematics

### Manipulator Jacobian derivation

With the DH homogeneous matrices, $p(q)$ is the end-effector position and $z_i$ is the axis of joint $i$ in the base frame. The geometric Jacobian is:

$$
J(q)=\begin{bmatrix} J_v\\ J_w \end{bmatrix},\qquad
J_{v,i}=z_i\times(p-p_i),\qquad
J_{w,i}=z_i
$$

where `J_v` describes linear velocity and `J_w` angular velocity. `Manipulator_jacobian.py` computes the Jacobian with this formula and verifies it by central differences:

$$
J_{v,i}\approx\frac{p(q+\Delta e_i)-p(q-\Delta e_i)}{2\Delta}
$$

It also prints the rank, singular values and manipulability $w=\sqrt{\det(J_vJ_v^T)}$ to detect near-singular regions.

### Numerical IK: Newton-Raphson and DLS

`Inverse_kinematics.py` iterates with Newton-Raphson or Damped Least Squares:

$$
e=p_d-p(q),\qquad
J^\dagger=J^T(JJ^T+\lambda^2I)^{-1},\qquad
q_{k+1}=q_k+J^\dagger e
$$

Newton-Raphson uses the pseudoinverse `pinv(J)`. DLS adds the factor $\lambda$ for stability near singularities. The pose solver combines the position error and axis-angle orientation error into a 6D error vector.

### Analytical IK

`Analytical_ik.py` gives a closed-form solution for the first three joints of the UR3e DH model. With the target expressed for frame 3:

$$
r=\sqrt{p_x^2+p_y^2},\qquad h=L_B-p_z
$$

Using the law of cosines:

$$
\cos q_3=\frac{r^2+h^2-a_2^2-a_3^2}{2a_2a_3}
$$

$$
q_3=\pm\cos^{-1}(\cos q_3),\qquad
q_2=\operatorname{atan2}(h,r)-\operatorname{atan2}(a_3\sin q_3,a_2+a_3\cos q_3),\qquad
q_1=\operatorname{atan2}(p_y,p_x)
$$

This solves the position of frame 3 only, not the full 6-DOF end-effector pose. For a full target, the wrist-center pose is needed before solving $q_4,q_5,q_6$; this is currently handled by the DLS pose solver.

Related files:
- `Manipulator_jacobian.py`: geometric Jacobian and finite-difference check.
- `Analytical_ik.py`: two-link analytical IK for $q_1,q_2,q_3$.
- `Inverse_kinematics.py`: Newton-Raphson, position DLS and pose DLS.
- `Inverse_kinematics_mjc.py`: runs a sequence of numerical IK targets in the MuJoCo viewer.

## Workflow

1. Load the UR3e model from `ur3e.xml`.
2. Compute forward kinematics with `Forward_kinematics.py`.
3. Solve inverse kinematics with `Inverse_kinematics.py`.
4. Verify FK/IK in MuJoCo (`simulation_check.py`, `validate_IK_mjc.py`).
5. View the robot (`view.py`, `Inverse_kinematics_mjc.py`).

## Notes

- Python scripts need an environment with MuJoCo and NumPy.
- Quick check: run `Forward_kinematics.py` for FK, `Inverse_kinematics.py` for IK and `simulation_check.py` to compare with MuJoCo.

## Course information

Class 175802 – Group 10 – Semester 20261 – Instructor: Đỗ Đăng Khoa

Members: Vũ Xuân Phúc (group leader), Trịnh Thế Phong, Phạm Đăng Nam, Nguyễn Trọng Viễn

**Topic 10:** pick up objects from a table, pass through an elevation waypoint to avoid collisions, and place them on a shelf; control both the position and orientation of the end-effector.

### Status against the assignment

| Work package | Status in the repository |
|---|---|
| WP1: model, DH, forward kinematics | Done |
| WP2: Jacobian, inverse kinematics, singularity | Mostly done; analytical IK only solves q1–q3 |
| WP3: trajectory generation | Not yet (only linear joint interpolation for display) |
| WP4: dynamics and control | Not yet |
| WP5: engineering analysis | Not yet |

## Software versions and installation

Tested with Python 3.13, MuJoCo 4.2.0 and NumPy 2.5.3.

```bash
git clone https://github.com/PhongTrinh896/UR3e_IntroductionToRobotics.git
cd UR3e_IntroductionToRobotics
pip install numpy mujoco
```

## Reproducing the results

The project does not yet have a single entry point (`main.py`). Run the scripts one by one:

```bash
cd ur3e_kinematics
python3 Forward_kinematics.py      # A_i, T06, Jacobian
python3 Inverse_kinematics.py      # DLS and Newton-Raphson IK
python3 Analytical_ik.py           # analytical IK for q1-q3
python3 Manipulator_jacobian.py    # Jacobian and singularity checks
python3 simulation_check.py        # FK comparison with MuJoCo
```

View the robot (from the root folder): `python3 ur3e_robot_description/view.py`

**Two files still contain a machine-specific path.** Before running them, set `MODEL_PATH` in `Inverse_kinematics_mjc.py` and `IK_testings/validate_IK_mjc.py` to the path of `ur3e_robot_description/ur3e.xml` on your machine. Then, from the root folder:

```bash
python3 ur3e_kinematics/Inverse_kinematics_mjc.py
PYTHONPATH=ur3e_kinematics:. python3 ur3e_kinematics/IK_testings/validate_IK_mjc.py
```

(The `PYTHONPATH=...` syntax is for Linux/macOS.)

## DH table

| i | α (deg) | a (mm) | d (mm) | θ |
|---|---|---|---|---|
| 1 | −90 | 0 | d1 = 151.85 | q1 |
| 2 | 0 | a2 = 243.65 (see note) | 0 | q2 |
| 3 | 0 | a3 = 213.20 | 0 | q3 |
| 4 | −90 | 0 | d4 = 131.05 | q4 |
| 5 | 90 | 0 | d5 = 85.35 | q5 |
| 6 | 90 | 0 | d6 = 92.10 | q6 + 180° |

Note: the code uses a2 = 243.65 mm, while the report states 243.55 mm.

## Test results

| Test | Result |
|---|---|
| FK vs. MuJoCo, 20 random configurations | Position error: mean 0.98 mm, max 1.67 mm; rotation error 0.000000 rad |
| Jacobian vs. finite difference (random configuration) | Difference 8.2e-11 |
| IK (DLS), 20 random configurations | 18/20 passed; mean error 0.63 mm, max 1.19 mm |

The IK results were measured after fixing the path as described above. Errors are relative to the MuJoCo model.

## External libraries

- NumPy: matrix operations, pseudoinverse, SVD.
- MuJoCo: simulation, visualization and independent verification.

FK, the Jacobian and the IK iterations are implemented by the team.

## Model conversion history

The model was converted from URDF to MJCF:

1. Converted DAE meshes to OBJ.
2. Processed the geometry with `obj2mjcf`.
3. Kept the visual geometry in MuJoCo.
4. Added a tracking light, actuators, damping and a keyframe.
5. Created collision geometry and a demo scene.

## License

The model is released under the [BSD-3-Clause License](ur3e_robot_description/LICENSE.txt).
