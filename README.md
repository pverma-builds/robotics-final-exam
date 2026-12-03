# Robotics final exam: interactive simulations

**▶ Live site: https://pverma-builds.github.io/robotics-final-exam/**

Solutions to the five final-exam tasks of **MA060050 Robotics (Skoltech, 2026)**, in two forms:

1. **Python** scripts and a notebook, the graded solutions, each with a built-in self-check.
2. **A website** (`docs/`, served by GitHub Pages) that runs the same maths live in the browser. Move a slider and the torques, Jacobians, FK/IK and the SLAM solution are recomputed instantly. Out-of-range requests appear as **red ghosts**, end-effector paths are traced, and small RGB frames mark every coordinate system (X red, Y green, Z blue).

| # | Task | Python | Interactive page |
|---|---|---|---|
| 1 | **iSoRA 4-DoF arm, statics**: joint torques by force propagation and by τ = ⁵Jᵀ·F | [`task1_isora_statics/`](task1_isora_statics) | [task1.html](https://pverma-builds.github.io/robotics-final-exam/task1.html) |
| 2 | **UR3 dynamics**: iterative Newton-Euler, τ = M(q)q̈ + V + G | [`task2_ur3_dynamics/`](task2_ur3_dynamics) | [task2.html](https://pverma-builds.github.io/robotics-final-exam/task2.html) |
| 3 | **Omni robot**: IK/FK, circle / rectangle / zig-zag paths, odometry, ROS 2 + Gazebo package | [`task3_omni_robot/`](task3_omni_robot) | [task3.html](https://pverma-builds.github.io/robotics-final-exam/task3.html) |
| 4 | **Inverted Delta robot**: 3-sphere FK, closed-form IK, workspace, trefoil + sandglass paths | [`task4_delta_robot/`](task4_delta_robot) | [task4.html](https://pverma-builds.github.io/robotics-final-exam/task4.html) |
| 5 | **Graph SLAM**: graph variants (loop closures, ring edges, Schur) + bearing-only camera | [`task5_graph_slam/`](task5_graph_slam) | [task5.html](https://pverma-builds.github.io/robotics-final-exam/task5.html) |

<p>
<img src="task4_delta_robot/mech1_2D_trefoil.gif" width="49%" alt="Delta robot following a trefoil">
<img src="task3_omni_robot/omni_rectangle.gif" width="49%" alt="Omni robot on a rectangle">
</p>

## What you can change on the website

- **Task 1:**
  - joint angles, or an IK target, or a circle path for the tool;
  - the force and moment at the tool, in the tool or base frame;
  - link lengths and joint limits.

  It shows both torque methods side by side, ⁵Jᵀ, ⁰J, every DH transform and the manipulability.
- **Task 2:**
  - q, q̇ and q̈ for all six joints, or a smooth A → B trajectory;
  - payload, gravity, link masses;
  - inertia off (exam) or the real UR3 tensors;
  - torque and joint limits.

  It shows the M·q̈ / V / G split, the 6×6 M matrix, and energy and symmetry checks, on the official UR3 model.
- **Task 3:**
  - path shape and size, speed;
  - heading mode (facing the path, or fixed and sliding sideways);
  - R, L, wheel angles, wheel speed limit;
  - wheel slip, encoder noise, odometry feedback.

  You can also drive by hand (Vx, Vy, ω) or set wheel speeds directly (FK).
- **Task 4:**
  - motor angles (FK), platform position (IK), or five paths;
  - mechanism 1, mechanism 2 or custom geometry;
  - workspace resolution.

  It shows the per-leg A, B, K and both IK roots, and the Jacobian with a singularity check.
- **Task 5:**
  - loop-closure topology, ring edges, Schur complement;
  - bearing-only factors with start depth and minimum views;
  - all noise levels, sensor range, number of poses, seed, solver settings.

  You can step through Levenberg-Marquardt and watch the cost curve and the sparsity of H. A comparison table collects your runs.

## Verified against the Python

| Task | Check | Python | Website |
|---|---|---|---|
| 1 | τ at q = [30, 20, −15, 45]°, F = [10, 5, −2] N | 3.9118, 2.0681, −0.3536, 1.2500 | identical |
| 2 | τ at the exam example | 0.3427, −12.4982, −6.6713, −0.7873, 0.1847, 0 | identical |
| 3 | FK matrix R·J⁻¹ vs lecture slide 21 | 0.0156 / −0.009 / 0.018 / −0.0524 | identical |
| 4 | workspace range, mechanism 1 | x ±62.4, y −69.1…63.0, z −98.2…34.8 mm | identical |
| 5 | vanilla graph ATE / landmark RMSE / iterations | 0.023 / 0.077 / 5 | 0.026 / 0.076 / 5 (different random numbers) |

## Run the Python versions

```bash
python -m venv .venv && source .venv/bin/activate
pip install numpy sympy matplotlib scipy jupyter pillow
cd task1_isora_statics && python isora_statics.py
```

- Task 3: `python omni_kinematics.py` (add `gif` to save GIFs).
- Task 4: `python inverted_delta.py 1` (or `2`).
- Task 5: open `task5_graph_slam/graph_slam_part5_solution.ipynb`.
- The ROS 2 / Gazebo package for Task 3 is in `task3_omni_robot/gazebo/omni_exam`. Run it with `ros2 launch omni_exam omni_three.launch.py`; it's tested on ROS 2 Lyrical / Gazebo Sim 10.

Explanations of every step: [`DEFENCE_NOTES.md`](DEFENCE_NOTES.md).

## Credits

- The website uses [three.js](https://threejs.org) (MIT).
- UR3 3D meshes and parameters come from [Universal Robots ROS 2 Description](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description) (BSD-3-Clause, licence in `docs/assets/ur3/LICENSE_UR.txt`).
- The graph SLAM notebook, Parts 0–4, is course material; Part 5 is the exam solution.
