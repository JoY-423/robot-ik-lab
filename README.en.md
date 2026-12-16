# RoboLab 2.0 · Interactive Robotics Lab

[简体中文](README.md) · **English**

Configure serial and parallel robots in your browser, inspect forward and inverse kinematics, manipulability, and joint-limited trajectories. The project pairs a **3D Mechanism Workbench (PBR Studio)** with an **Inverse Kinematics Lab**, supports **Deep Space Dark / Publication Light** themes, bundles all dependencies locally for offline use, and lets you hand off serial arm configurations between workbenches in one click.

[Open the 3D Mechanism Workbench](https://joy-423.github.io/robot-ik-lab/studio.html) · [Open the Inverse Kinematics Lab](https://joy-423.github.io/robot-ik-lab/)

To work offline, download and extract the repository, then open `studio.html` or `index.html` directly in a browser. The interface uses Chinese labels.

## 3D Mechanism Workbench (`studio.html`)

Powered by a **Three.js WebGL PBR rendering pipeline** (procedural brushed-metal, carbon-fiber, and powder-coat textures, PMREM softbox reflections, and soft shadows) with seamless **2D Canvas fallback** for non-WebGL or headless test environments. Includes an interactive **3D ViewCube**, perspective/orthographic projection toggle, and **PNG snapshot export**.

### Preset gallery & serial arm

Configure up to eight active joints (`R` revolute and `P` prismatic), choose among **6 classic robot presets** (*Default 4-DOF Hybrid*, *SCARA 4-DOF*, *UR-style 6-DOF*, *PUMA 560 Spherical-Wrist*, *Delta Parallel*, and *Stewart 6-DOF Platform*), and switch among **Parallel Gripper**, **Vacuum Suction**, and **Laser Probe** end-effectors.

- **3D Translation Gizmo & Real-Time IK**: Toggle **3D Drag (`G`)** to pull the end-effector axes in real time using **DLS (Damped Least Squares)**, **CCD (Cyclic Coordinate Descent)**, or **Box-Constrained QP**, with live solver iteration, residual, and timing telemetry. Toggle **Auto Demo (`D`)** and **Trail (`T`)** for 3D figure-8 trajectory tracking.
- **Manipulability Ellipsoid & Matrix Highlighting**: Toggle **Manipulability (`E`)** to render the 3D Yoshikawa manipulability ellipsoid, condition number $\kappa$, and isotropy readout. Hover any column of the $4\times 4$ homogeneous transform matrix to highlight the corresponding end-effector basis axis or position vector in 3D.
- **URDF Import / Export & Cross-Workbench Handoff**: Import and export serial URDF chains with asymmetric joint limits and exact tip-link round-tripping (off-axis ROS URDF joint origins are approximated onto RoboLab's local `+X` serial link convention). Click **Solve in IK Lab →** to send rotary chains and joint limits directly to `index.html`.

![Serial arm PBR rendering, gripper end-effector, reachable workspace cloud, and pose comparison panel](assets/studio-serial.png)

### Delta parallel robot

Three overhead driven arms connect to the moving platform through three pairs of fixed `212 mm` carbon-fiber rods, constraining the platform to pure XYZ translation. Switch between **Forward Kinematics (drive angles)** and **Analytical Inverse Kinematics (target XYZ)**, or drag the platform directly with the 3D Gizmo.

![Delta platform with three driven arms, three pairs of rods, and bidirectional FK/IK controls](assets/studio-delta.png)

### Stewart platform & loop closure exercise

Adjust X, Y, Z, roll, pitch, and yaw to compute the six actuator lengths (`210–320 mm` stroke) together with **per-leg ball/universal joint tilt angles and maximum joint tilt warnings** (`> 35°`). The **Loop Closure Exercise (闭环误差练习)** models explicit multi-branch stations and visualizes rigid-platform fitting residuals when branch displacements conflict.

![Stewart 6-DOF platform with telescoping actuators, per-leg tilt readouts, and pose matrix](assets/studio-stewart.png)

All four modes export **JSON pose reports** and **CSV workspace samples** (respecting asymmetric joint bounds). Click **Record Position (记录当前位置)** and adjust the mechanism to compare per-axis deltas and straight-line displacement.

### Particle & cutaway interaction

Turn on **Particle Cutaway (`P`)** to inspect any mechanism as a spatial point cloud:
- **Part Isolation & Exploded View**: Click a part or choose from **Highlight Part (高亮部件)**, then click **Isolate Part (仅看此件)** to hide other parts (hidden parts cannot be clicked accidentally); **Restore Full Machine (恢复整机)** preserves your selection, camera, explosion, and section state. Use **Explode / Reassemble** to inspect assembly structure.
- **Three Dual-Theme Visual Styles**: **Surface Particles (表面粒子)** with normal shading, **Engineering Blueprint (工程蓝图)** with clipped CAD wireframes, and **Nebula Particles (星云粒子)** — all tuned for high contrast in both Dark and Publication Light themes.
- **Three-Axis Sectioning & Reciprocating Scan**: Slice along X, Y, or Z with **Auto Scan / Pause Scan**, manual slider takeover, **Reverse Kept Side**, live millimeter readouts, and translucent section caps. Click **Six-Leg Section Demo (六支链剖切示例)** to load a tilted Stewart pose (`X = 20 mm, Y = −15 mm, Z = 250 mm`, roll `15°`, pitch `−12°`, yaw `18°`) and sweep a Z section across the `168 mm` outer barrels and inner piston rods. View operations never alter pose math or JSON/CSV exports. Explode, isolation, and sectioning interactions draw inspiration from [MechLab](https://github.com/zxy041013/mech-particle-lab).

### Mechanism references

- Serial arm references: [MoveIt Panda diagrams](https://moveit.picknik.ai/humble/doc/tutorials/quickstart_in_rviz/quickstart_in_rviz_tutorial.html) · [Panda model in MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/main/franka_emika_panda)
- Parallel mechanism references: [ABB Delta product images](https://one.robotics.abb.com/en/robots/p/IRB-360) · [MathWorks Stewart platform model](https://www.mathworks.com/help/sm/ug/stewart-platform.html) · [Gazebo closed-loop four-bar example](https://get.gazebosim.org/tutorials?tut=kinematic_loop)

## Inverse Kinematics Lab (`index.html`)

Configure `1–6` revolute joints (`20–250 mm` link lengths) in planar or 3D spatial mode, drag the target interactively, monitor **manipulability $w$ and condition number $\kappa$**, and click **Open in 3D Workbench →** to inspect the solved pose in the 3D PBR viewport.

| Example | What to try |
| --- | --- |
| Normal pick and place | Expand **Trajectory Validation, Velocity Curves, and Joint Limits**, click **Play Trajectory** (`0.5x / 1x / 2x` speed and loop), inspect synchronized quintic **$q(t)$, $\dot{q}(t)$, and $\ddot{q}(t)$** charts, and toggle **Overlay Linear Interpolation (MoveL)** to compare curved joint-space paths against straight-line Cartesian paths. |
| Joint limit exceeded | Compare Elbow-A / Elbow-B branches (planar 2-DOF enables **Auto-Select Solution** by default) and inspect highlighted out-of-limit joints. |
| Unreachable target | Compare against exact 2D joint-limited workspace contours or 3D Halton samples, open **View Calculations and Matrices**, and hover any column of $T_0^n$ or Jacobian $J$ to highlight its physical meaning. |

![Planar two-joint IK comparison, MoveL linear overlay, and quintic velocity curves](assets/trajectory.png)

![Projected end-effector samples for spatial joint axes and limits](assets/trajectory-spatial.png)

The planar 2-DOF arm uses a closed-form law-of-cosines solver (including folded equal-link origin classification `none` / `one` / `continuous`), while general chains use adaptive singularity-damped least squares with backtracking line search. Collision, dynamics, and hardware control are outside the simulation scope.

## Local tests

```sh
node --test
```

71 automated tests cover serial FK/IK (`DLS` / `CCD` / `QP`), asymmetric-limit workspace sampling, quintic motion profiles and `MoveL` Cartesian paths, manipulability ellipsoids, bidirectional Delta FK/IK, Stewart leg strokes and per-leg ball-joint tilt angles, URDF round-trip serialization, URL state encoding, and particle depth hierarchy, isolation picking, and reciprocating section scans.
