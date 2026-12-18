# RoboLab 2.0 · Interactive Robotics Lab

[简体中文](README.md) · **English**

Configure serial and parallel robots in your browser, inspect forward and inverse kinematics, manipulability, and joint-limited trajectories. The project pairs a **3D Mechanism Workbench (PBR Studio)** with an **Inverse Kinematics Lab**, supports **Deep Space Dark / Publication Light** themes, bundles all dependencies locally for offline use, and lets you hand off serial arm configurations between workbenches in one click.

[AXIAL six-axis hexagon demo](https://joy-423.github.io/robot-ik-lab/studio.html?example=axial) · [Five-axis workcell demo](https://joy-423.github.io/robot-ik-lab/studio.html?example=workcell) · [Open the 3D Mechanism Workbench](https://joy-423.github.io/robot-ik-lab/studio.html) · [Open the Inverse Kinematics Lab](https://joy-423.github.io/robot-ik-lab/)

## Classroom demos

### Draw the RoboLab hexagon with AXIAL

[Play the demo](https://joy-423.github.io/robot-ik-lab/studio.html?example=axial) or click **AXIAL 六轴臂 · 画六边形** on the home page or in the 3D workbench. The same entry is available under **经典构型库** (presets). The model and motion data are bundled, so opening `studio.html` offline also works.

The arm from the film appears at 40% scale. J1 rotates around the vertical Z axis with the shoulder 168 mm directly above the base. The laser tip traces a regular hexagon with **98 mm** sides in a vertical plane. The workbench computes the tip positions from 61 joint samples. The two-second simulated recording plays at **0.5×** by default, completing the drawing in about four seconds.

- Click **暂停回放** (pause) below the viewport, then scrub or change speed under **孪生回放** (replay). Press **D** to redraw from the start and **T** to toggle the trail.
- WebGL shows the detailed housings and joints from the film. The fallback view shows a simplified arm and the same path.

[![AXIAL after completing the RoboLab hexagon in the 3D workbench](assets/studio-axial.png)](https://joy-423.github.io/robot-ik-lab/studio.html?example=axial)

### Five-axis workcell

Open the [five-axis workcell](https://joy-423.github.io/robot-ik-lab/studio.html?example=workcell) and select **播放记录** (play recording) below the viewport. Watch the base turn. J1 rotates about the vertical Z axis and the first link rises 100 mm along +Z. The shoulder stays directly above the base at all 65 samples. The workpiece and locating block have moved to match the new reach.

During the eight-second replay, compare the holding torque of J2 and thrust of J4 on the right. Pause, change the links from aluminum to carbon steel, then choose **应用参数** (apply). Compare the self-weight and tool-load columns. The demo simulates motion and static loads without hardware or grasp contact.

![Five-axis workcell with a scene tree, static loads and simulated playback](assets/studio-engineering.png)

### Other experiments

Open the [3D Mechanism Workbench](https://joy-423.github.io/robot-ik-lab/studio.html) in a desktop browser. No account or installation is required. Enable WebGL for 3D dragging, manipulability ellipsoids, and PNG export. The interface uses Chinese labels.

1. Under **经典构型库** (presets), choose **UR 风格 6-DOF 协作臂**. Click **自动演示** (start demo) and watch the tool path and position readings change.
2. Click **停止演示** (stop demo), then **粒子剖切 → 剖切 → 六支链剖切示例**. This starts a section scan through the six Stewart platform legs. Click **暂停扫描** (pause scan) and move the slider to inspect the cylinders and piston rods.
3. Open the [Inverse Kinematics Lab](https://joy-423.github.io/robot-ik-lab/) with the default link lengths and joint limits. Enter `X = −78.044 mm` and `Y = 225.753 mm`. Branch A exceeds the first joint's limit. **自动选解** (auto-select) chooses branch B, which allows playback.

For offline use, extract the repository and open `studio.html` or `index.html` in a browser. The project includes [Three.js r147 and its license](vendor/three-LICENSE.txt).

## Serial-arm engineering tools

### Build a workcell with Chinese commands

Choose **串联机械臂 → 对话建模** (serial arm → modeling chat). Enter the commands below one at a time. Press Enter to apply each one. The browser uses a local rule-based parser for supported objects and parameters. It requires no external model, account, or key. Out-of-range input leaves the scene unchanged. **撤销上一步** restores the state before the previous modeling command.

| Example input | What to look for |
| --- | --- |
| `生成 RZ-RY-PZ 三轴机械臂，杆长 100、150、60 mm` | Revolute joints about local Z and Y followed by translation along local Z. Also try `生成六轴机械臂` or `生成 SCARA 机械臂`. |
| `把第二根连杆改成 180 mm，J2 限位 -90 到 60 度` | Set link 2 to 180 mm and restrict J2 to −90° through 60°. The workspace and solver share these bounds. |
| `添加 650×450×200 的钢制工作台` | Add a steel table. Its top sits at Z = −32 mm in the base frame to leave room for the mounting pedestal. |
| `添加一个直径 60 高 85 的圆柱工件` | Place a cylinder on the table. Box-shaped parts are also available. |
| `把它向右移动 50 mm，旋转 30 度` | Move the selected object 50 mm along +X and rotate it 30° about Z. |
| `连杆改成碳钢，末端负载 500 g` | Set carbon steel links and a 500 g payload. Inspect joint holding torques and thrusts. |

### Import and save

**3D frames and link directions**　World +Z points up. On the default four-axis arm the first link rises 104 mm along local +Z. In the three-axis exercise and five-axis workcell, the shoulder stays at (0, 0, 100) mm in the base frame as J1 turns. You can set the joint axis and link direction separately. Planar XY and SCARA keep their geometry. Older scenes without `linkAxis` still use local +X.

**Three-axis exercise**　In the regular workbench, choose **场景树 → 下载三轴工位练习文件** to download the files. Offline, select them from the extracted `examples` folder. Import the [three-axis robot](examples/workcell.urdf), click **＋工作台** to add a table, then import the [flanged bushing](examples/flanged-bushing.stl). Under **孪生回放**, load the [simulated joint recording](examples/workcell.csv). At 3 seconds J3 should reach its 60 mm limit along local Z. The tool position should be about (185.61, 49.73, 255.81) mm. Save and reopen the scene to check the joints and workpiece position.

- **关节参数** (joint parameters) lets you expand **限位** for each joint and apply new bounds. The interface reports any adjustment to an out-of-range current value.
- **场景树 → 导入 URDF** (scene tree → import URDF) reads a single chain of up to eight active joints. Radians become degrees and meters become millimeters. Negative axes reverse the mapped bounds. Negate the corresponding original telemetry column too. Supported link lengths are 20–250 mm. Offsets along local +X, +Y and +Z retain their direction. Diagonal or negative offsets and frame rotations trigger an approximation notice. Positive `effort` and `velocity` values are preserved. Missing drive parameters export as zero for classroom exchange.
- **场景树 → 导入 STL** accepts ASCII and binary STL. The default unit is mm. If the longest dimension is below 2 or above 1200, the importer scales it to 100 mm and prompts you to check. Select an object in the tree or WebGL viewport to change its bottom-center coordinates, Z rotation, material or scale. Limits are 32 MB per STL, 32 objects and 100,000 triangles per scene. Meshes are static geometry, with no inferred joints or automatic payload.
- **保存场景 / 打开场景** (save/open scene) uses `RoboLab.scene.json`. The file includes the arm, joint positions and bounds, end effector, tables, meshes, static load settings, loaded recording and playback position. Playback reopens paused. Pose JSON is a report only. Parallel mechanisms and particle sections temporarily hide scene objects.

### Joint recording playback

Use **孪生回放** (recording playback) to download a CSV example for the current chain or load your own recording. This example matches the RZ–RY–PZ chain above.

```csv
time_s,J1_deg,J2_deg,J3_mm
0,0,-20,0
0.5,15,-35,20
2,30,-10,40
```

Use strictly increasing `time_s` or `time_ms` followed by columns J1 through Jn. Unit suffixes are optional. Angles are in degrees and prismatic displacements in millimeters. The importer checks all 2–50,000 samples against position bounds before linear interpolation. Scrub the timeline, inspect individual joint curves or change playback speed. Reload the recording after changing the mechanism or limits. Playback does not check velocity, acceleration or collisions and sends no hardware commands.

### Static loads

Each link is modeled as a uniform round tube. For outer diameter $D$, wall thickness $t$ and length $L$ in meters, mass is $m=\rho\pi t(D-t)L$. Example densities in kg/m³ are 2700 for [6061 aluminum](https://materialsdata.nist.gov/bitstream/handle/11115/179/Properties%20of%20Wrought%20Aluminum.pdf?isAllowed=y&sequence=3#page=41), 7850 for [carbon steel](https://long-canada.arcelormittal.com/wp-content/uploads/2025/01/ArcelorMittal-EPD_Rebar_MBQ_WireRods_Sept25_2024.pdf#page=7) and 1040 for [ABS](https://matpolymer.com/tds/ABS%20GP22.pdf#page=2). The payload acts at the kinematic tip. Gravity acts along base −Z at [standard gravity](https://physics.nist.gov/cgi-bin/cuu/Value?gn=) of 9.80665 m/s². Optional external forces use base-frame coordinates.

At each joint the calculation includes downstream link weights at their midpoints and the resultant tip force. The holding effort opposes the projected moment about a revolute axis (N·m) or the projected force along a prismatic axis (N). Positive values point along the positive joint axis. Arrows show direction only. See [open-chain statics in Modern Robotics](https://modernrobotics.northwestern.edu/nu-gm-book-resource/5-2-statics-of-open-chains/). For a horizontal 200 mm link along +X rotating about +Y, adding 2 kg at the tip changes holding torque by −3.92266 N·m.

These estimates describe static equilibrium at each pose. The model omits motors, gearboxes, gripper weight, contact, friction and inertial effects. It cannot establish hardware safety, finite-element stress or rated capacity.

## 3D Mechanism Workbench (`studio.html`)

The 3D viewport uses Three.js and WebGL to render brushed metal, carbon fiber, and powder-coated surfaces with environment reflections and soft shadows. The upper-right controls include a **ViewCube**, perspective and orthographic projections, and **PNG export**. If WebGL is unavailable, the workbench attempts to display a basic Canvas view.

### Preset gallery & serial arm

Configure up to eight active joints (`R` revolute and `P` prismatic), choose among **7 classic robot presets** (*Default 4-DOF Hybrid*, *AXIAL 6R*, *SCARA 4-DOF*, *UR-style 6-DOF*, *PUMA 560 Spherical-Wrist*, *Delta Parallel*, and *Stewart 6-DOF Platform*), and switch among **Parallel Gripper**, **Vacuum Suction**, and **Laser Probe** end-effectors.

- **3D Translation Gizmo & Real-Time IK**: Toggle **3D Drag (`G`)** to pull the end-effector axes in real time using **DLS (Damped Least Squares)**, **CCD (Cyclic Coordinate Descent)**, or **Box-Constrained QP**, with live solver iteration, residual, and timing telemetry. On the UR-style arm, toggle **Auto Demo (`D`)** and **Trail (`T`)** for 3D figure-8 trajectory tracking.
- **Manipulability Ellipsoid & Matrix Highlighting**: Toggle **Manipulability (`E`)** to render the 3D Yoshikawa manipulability ellipsoid, condition number $\kappa$, and isotropy readout. Hover any column of the $4\times 4$ homogeneous transform matrix to highlight the corresponding end-effector basis axis or position vector in 3D.
- **URDF Import / Export & Cross-Workbench Handoff**: Import and export serial URDF chains with asymmetric limits, positive axis-aligned offsets and the terminal link length. Click **Solve in IK Lab →** to send rotary chains and joint limits directly to `index.html`.

![Default four-axis serial arm with an upright base link, joint settings and tool pose](assets/studio-serial.png)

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

Configure a planar or spatial arm with `1–6` revolute joints and `20–250 mm` links. Drag the target to inspect joint margins, manipulability $w$, and condition number $\kappa$. Click **在三维机构工作台查看当前构型** to open the pose in 3D. The URL fragment `#arm=` carries link lengths, axes, joint angles, and limits with decimal precision. When returning from the 3D workbench, the lab takes up to six revolute joints, skips prismatic joints, and solves within its supported ranges.

- **Workspace** — For a planar two-link arm, blue shading means at least one solution meets the joint limits at the target. Dashed circles show the geometric bounds under full rotation. Playback also checks the starting pose. A single planar joint traces an arc or a point. Larger planar arms and spatial configurations use samples.
- **Elbow selection** — Click **解 A** or **解 B** to lock a branch. Click **自动选解** to switch to a feasible branch when the current one exceeds a limit.
- **Path comparison** — Change speed during playback. The MoveL overlay checks discrete samples along a straight line. Feasibility between samples is unverified. Playback uses joint-space interpolation.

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

The 105 automated tests cover AXIAL mesh and tool-tip alignment, hexagon closure, skipped frames and seeking, link directions, shoulder height, kinematics and trajectories, particles, joint limits, precision across pages, Chinese modeling commands, STL and URDF, the three-axis exercise files, scene round trips, CSV interpolation and malformed input, and static equilibrium for mixed revolute and prismatic joints.
