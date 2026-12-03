# Robotics (MA060050) – Final Exam 2026-12-03: solutions + defence notes

**Full step-by-step study guide:** `03 Notes/Final Exam Study Guide/` (files 00–08). The code was simplified on 2026-12-03; the first versions are in `_old_versions_v1/`.

Tasks PDF: `07 Exams/Final/Final Exam Tasks 2026 (official, 2026-12-03).pdf`.
All code runs with the course venv. In the VS Code terminal (opened in `05 Labs & Code`):

```bash
source .venv/bin/activate
```

| Task | Folder | Run | Output |
|---|---|---|---|
| 1 iSoRA statics | `task1_isora_statics/` | `python isora_statics.py` | DH matrices, τ formulas, ⁵Jᵀ, numeric example |
| 2 UR3 dynamics | `task2_ur3_dynamics/` | `python ur3_newton_euler.py` | τ, M, V, G, checks, `torques_trajectory.png` |
| 3 Omni robot | `task3_omni_robot/` | `python omni_kinematics.py` (add `gif` to save GIFs, ≈2 min) | `omni_circle/rectangle/zigzag.gif` + PNGs |
| 3 Gazebo (VM) | `task3_omni_robot/gazebo/omni_exam/` | see "Task 3 in Gazebo" | robot drives in Gazebo |
| 4 Inverted Delta | `task4_delta_robot/` | `python inverted_delta.py 1` (or `2`; add `gif` to save GIFs) | workspace PNG/CSV, trefoil + sandglass GIFs |
| 5 Graph SLAM | `task5_graph_slam/` | open `graph_slam_part5_solution.ipynb` (Run All) | tables + plots (also `.html`) |

Every task has a built-in **self-check**, so you can say "I verified it" and show how.

---

## Task 1: iSoRA static forces (L10)

**DH (Craig/modified) from the drawing.** Base: Z0 up, Y0 right, X0 towards you.

| i | α(i-1) | a(i-1) | dᵢ | θᵢ | joint |
|---|---|---|---|---|---|
| 1 | +90° | 0 | 0 | q1 − 90° | shoulder pitch (axis −Y0) |
| 2 | −90° | 0 | 0 | q2 + 90° | shoulder roll (axis X0) |
| 3 | +90° | 0 | L1 | q3 + 90° | upper-arm yaw (axis along the arm) |
| 4 | −90° | 0 | 0 | q4 − 90° | elbow (axis −Y0) |
| 5 | 0 | L2 | 0 | 0 | tool point, where ⁵F acts |

The ±90° offsets make q = 0 match the drawing (arm hanging straight down). The script checks this: tool at (0, 0, −(L1+L2)), X5 = −Z0, Y5 = X0, Z5 = −Y0.

**Results (⁵N = 0):**
- τ4 = L2·fy, τ3 = L2·fz·sin q4. The full τ1 and τ2 formulas are printed by the script.
- ⁵Jᵀ (4×3):
  `[[L1 s4 c2 c3, (L1 c4 + L2) c2 c3, −L1 s3 c2 − L2 s2 s4 − L2 s3 c2 c4], [−L1 s3 s4, −(L1 c4 + L2) s3, −(L1 + L2 c4) c3], [0, 0, L2 s4], [0, L2, 0]]`

**How it was solved and checked:**
1. Inward force propagation, exactly as on the slides: ⁱfᵢ = ⁱRᵢ₊₁ ⁱ⁺¹fᵢ₊₁, ⁱnᵢ = ⁱRᵢ₊₁ ⁱ⁺¹nᵢ₊₁ + ⁱPᵢ₊₁ × ⁱfᵢ, τᵢ = ⁱnᵢ·Ẑᵢ.
2. τ = ⁵Jᵀ ⁵F, with ⁵J = ⁵R₀ ⁰J and column i = Zᵢ × (P₅ − Pᵢ). The two methods agree symbolically (difference = 0).
3. Virtual work with finite differences of the FK gives the same numbers (error 4e-9).

**Likely questions**
- *Why ⁵J and not ⁰J?* F is given in frame 5, and τ = ⁰Jᵀ ⁰F = ⁵Jᵀ ⁵F (rotating both F and J leaves the work unchanged).
- *Why τ = JᵀF?* Virtual work: Fᵀδx = τᵀδq and δx = Jδq, so τ = JᵀF.
- *Singularities?* Where J loses rank. For example q4 = 0 (arm straight): ⁵Jᵀ row 3 becomes 0, so joint 3 cannot resist fz and τ3 = 0.
- No lengths were given on the slide. The example uses L1 = 0.30 m and L2 = 0.25 m; change `vals` in the script.

## Task 2: UR3 Newton-Euler dynamics (L11)

- The slide's table is **standard DH**. The lecture algorithm uses **Craig DH**, so the script converts it: α(i-1), a(i-1) shift one row down, and each CoM moves into the Craig frame with p = (aᵢ, 0, 0) + Rx(αᵢ)·p_std. The resulting table is the same as our midterm UR3 table (α = 0, 90, 0, 0, 90, −90).
- **Outward** (i = 0→5): ω, ω̇, v̇, v̇_C, then F = m v̇_C and N = Iω̇ + ω×Iω (N = 0 here because I = 0).
- **Inward** (i = 6→1): f, n, τᵢ = nᵢ·Ẑᵢ. Gravity comes in as ⁰v̇₀ = g·Ẑ₀ (the lecture trick).
- Written as **τ = M(q) q̈ + V(q, q̇) + G(q)**: G = NE with q̇ = q̈ = 0; V = NE with g = 0, q̈ = 0; M column j = NE with q̈ = eⱼ.
- **Checks:** G = ∂(potential energy)/∂q (error 1e-9); M = Σ mᵢ J_Cᵢᵀ J_Cᵢ (error 5e-11); M is symmetric.
- Example: q = [10, −60, 45, −30, 20, 15]°, q̇ = [0.5, −0.3, 0.4, 0.2, −0.6, 0.8] rad/s, q̈ = [1, 0.5, −0.8, 1.2, 0.3, −0.5] rad/s² gives τ = [0.34, −12.50, −6.67, −0.79, 0.18, 0] N·m.
- **Expect this question: why is τ6 = 0?** Link 6's CoM (0, 0, −0.02) lies on joint 6's own axis and its inertia is 0, so turning joint 6 moves no mass. A real UR3 has I6 ≠ 0.
- The plot shows gravity dominating (τ2 up to ~7 N·m), and dynamic terms are small at these speeds. τ2 = 0 at the start pose q2 = −90° (arm upright, CoM above the joint).

## Task 3: Omni robot (L12)

- IK: v = J·[Vx, Vy, ω] with J = [[cos30, −cos60, −L], [0, 1, −L], [−cos30, −cos60, −L]], and ωᵢ = vᵢ/R.
- FK = R·J⁻¹. The script prints it and it equals lecture slide 21 exactly (0.0156 / −0.009 / 0.018 / −0.0524). That is how R = 0.027 m and L = 0.172 m were found: R/√3 = 0.0156 and R/(3L) = 0.0524.
- Heading = direction of travel (the robot faces the path). The rectangle and the zig-zag use one rule: drive straight, stop, turn on the spot at each corner.
- Pipeline: desired pose → world velocity → **rotate into the robot frame** (Rᵀ(θ)) → IK wheel speeds → FK → integrate (odometry). The odometry error is 0.0 mm: FK is the exact inverse of IK.
- *Why rotate into the robot frame?* The wheel matrix J is fixed to the robot body, so it needs body velocities, not world ones.

### Task 3 in Gazebo (needs the Ubuntu VM): **tested 2026-12-03, works**
The package is already in the VM at `~/ros2_ws/src/omni_exam` and built. Open a **terminal on the VM desktop** (Ctrl+Alt+T):

```bash
source /opt/ros/lyrical/setup.bash && source ~/ros2_ws/install/setup.bash
```

```bash
ros2 launch omni_exam omni_gazebo.launch.py trajectory:=circle
```

Use `trajectory:=rectangle` or `trajectory:=zigzag` for the others. Stop with **Ctrl+C**, or just close the Gazebo window: that now stops everything. Each launch first kills any old sim.
The launch uses the **Ogre 1** renderer with shadows off, because Gazebo's default Ogre 2 flickers in the VMware VM. To try Ogre 2 anyway, add `render_engine:=ogre2`. To drive again in the same open Gazebo: `ros2 run omni_exam omni_traj --ros-args -p trajectory:=rectangle`.

What runs: the node computes IK wheel speeds (`/omni/wheel_speeds`), converts them back with FK and sends that twist to Gazebo (`/omni/cmd_vel`), with a small correction from `/omni/odom` (K = 1.5).

**All 3 robots side by side** (the best demo): circle (orange), rectangle (blue) and zig-zag (green), each drawn 1.6× bigger, with a see-through line on the floor showing its path and a legend board on the right. The camera aims itself at the scene.

```bash
ros2 launch omni_exam omni_three.launch.py
```

- Each robot runs its own copy of the node (`robot:=circle` etc. gives the topics `/circle/cmd_vel`, `/circle/odom`, `/circle/wheel_speeds`).
- **The robots keep driving until you stop them**: Ctrl+C, or close the Gazebo window. The circle and rectangle repeat their laps; the zig-zag turns round at the end and drives back, still facing forward. Add `loop:=false` for a single run (this works for both launch files). Checked for 100 s: still ≤ 6.3 mm from the lines in the second half, so there is no drift.
- Measured: every robot stays within 6.3 mm of its floor line (mean < 3 mm).
- Screenshot: `task3_omni_robot/gazebo_three_robots.png`.
- The world is generated by `gazebo/omni_exam/make_three_world.py`, using the same path functions the robots follow, so the lines always match. Run it again after changing a path, then `colcon build`.
- The node places the path where the robot actually stands (first odometry), so it works wherever a robot is spawned.

Measured in Gazebo (headless run, odometry logged):

| path | mean error | max error | heading error |
|---|---|---|---|
| circle | 3.5 mm | 8.7 mm | 0.4° |
| rectangle | 2.5 mm | 6.3 mm | 1.5° |
| zig-zag | 2.4 mm | 6.5 mm | 1.5° |

Fixes made while testing:
- The path is shifted to start where the robot spawns (0, 0). Before, the circle started 1 m away.
- The node waits for the first odometry message before moving.
- The node stops by itself when the path is done, with no traceback.
- The launch file sets `QT_QPA_PLATFORM=xcb`. The VM desktop is Wayland, and without it Gazebo's 3D view crashes.
- Flickering window: switched to Ogre 1 and turned shadows off.
- Closing the window used to leave the bridge running, and two sims would fight. The launch now cleans up first and shuts down with the window.

Things to see live: `ros2 topic echo /omni/wheel_speeds`, `ros2 topic echo /omni/odom`, `rqt_graph`.

## Task 4: Inverted Delta (L08), mechanism 1 (the code also runs mechanism 2)

- Aᵢ on the base plane at radius r_a, 120° apart. Bᵢ = Aᵢ + L1(cos θ·(towards O) + sin θ·Z). Cᵢ = P + r_c·uᵢ, with |BᵢCᵢ| = L2.
- **FK (3 spheres, slides 64–70):** shift each sphere centre by −r_c·uᵢ. Subtracting the sphere equations leaves two planes whose intersection is a line; the line meets sphere 1 at two points. Take the **lower** one (platform below the elbows, matching the exam plots).
- **IK per leg:** A cos θ + B sin θ = K, so θ = atan2(B, A) ± acos(K/√(A²+B²)). Keep the root inside the joint range on the same branch as the FK.
- Check: FK → IK round trip on 2000 random poses, error 1e-12°.
- Workspace (θ ∈ [0, 90]°, 26³ samples): x ±62 mm, y −69…63 mm, z −98…35 mm. It is bowl-shaped, with a peak in the middle and 3-fold symmetry.
- 4.2 **Trefoil** (size 50 mm, z = −32 mm) and 4.3 **Helix "sandglass"** (r_max 18 mm, height 55 mm): IK is checked at every point, so the curves lie inside the workspace. The animation draws the robot with **FK of the IK angles**, so the picture itself is a check.

## Task 5: Graph SLAM Part 5 (S03)

Parts 0–4 of Zion's notebook are kept unchanged, and vanilla still gives ATE 0.023 m and landmark RMSE 0.077 m.

| graph | ATE [m] | lm RMSE [m] | iterations |
|---|---|---|---|
| vanilla | 0.023 | 0.077 | 5 |
| sparse LC (end→start only) | 0.132 | 0.150 | 7 |
| dense LC (i→i+6, 12, 18) | 0.026 | 0.070 | 5 |
| ring edges (landmark–landmark) | 0.021 | 0.054 | 6 |
| Schur (landmarks eliminated) | 0.023 | 0.077 | 5 (same solution, exact) |
| dense + ring | 0.023 | **0.045** | 6 |

Bearing-only (camera), counted over the 54 landmarks seen from ≥2 poses:

| graph | ATE | lm RMSE | scale ratio |
|---|---|---|---|
| range-bearing | 0.023 | 0.060 | 0.999 |
| bearing-only (init depth 2/5/10 m) | 0.028 | 0.134 | 0.998 |
| bearing-only, no loop closure | 0.112 | 0.166 | 0.995 |

Key points:
- Scale is ≈1 only because the **odometry is metric**. A camera alone cannot recover scale.
- The 18 landmarks seen from a **single pose** have no depth information, so they are left out of the camera graph. In a first test they drifted hundreds of metres.
- The initial depth changes only how fast LM converges (10 m takes 30 iterations), not the answer.

## Not covered here
- **Arduino toolkit tasks** (team code + video; return the kit in the same arrangement or lose 1 point). These were announced on Telegram, not in the PDF.
