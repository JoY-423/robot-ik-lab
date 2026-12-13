# RoboLab 2.0 · Interactive Robotics Lab

[简体中文](README.md) · **English**

Configure a robot arm in your browser, see how its joints change the end-effector pose, and use pick-and-place examples to check target reachability and joint limits. Both workbenches run directly in the browser.

[Open the 3D Mechanism Workbench](https://joy-423.github.io/robot-ik-lab/studio.html) · [Open the Inverse Kinematics Lab](https://joy-423.github.io/robot-ik-lab/)

To work offline, download and extract the repository, then open `studio.html` or `index.html` in a browser. The workbenches and screenshots use Chinese interface labels.

The 3D workbench bundles [Three.js r147](vendor/three-LICENSE.txt). Enable WebGL in your browser for 3D dragging, the manipulability ellipsoid, and PNG export. Both workbenches remember your choice of dark or light theme in the browser.

## 3D Mechanism Workbench

Use **Robot Presets (经典构型库)** to load the default four-axis arm, SCARA, a UR-style six-axis arm, PUMA 560, Delta, or Stewart. These teaching models use simplified dimensions and joint configurations.

- Enable **3D Drag (3D 拖拽)** to move the end effector along X, Y, or Z. For serial arms, switch between a gripper, suction cup, and laser probe. Turn on **Manipulability Ellipsoid (可操作度椭球)** to compare motion capability across directions.
- In the Delta panel, switch between **FK (正解)** and **IK (逆解)** to compare arm angles and platform coordinates. The Stewart panel shows leg travel and ball joint tilt.
- Toggle **Perspective (透视)** and **Orthographic (正交)** projection, then use **Export PNG (导出 PNG)** to save the current view. Open **Shortcuts (快捷键)** for keyboard controls.

### Serial arm

Configure up to eight active joints. The third joint is prismatic (P) by default. Move its slider to see the fixed guide rail, the carriage, and the connected downstream links. Revolute joints (R) rotate about an axis fixed in the joint housing. Use **− / +** to zoom and **Fit (适应)** to frame the mechanism.

![Serial arm with revolute joints, a fixed guide rail, a moving carriage, and the Record Position button](assets/studio-serial.png)

### Delta parallel robot

Three driven arms are mounted on the overhead base. Each arm connects to the moving platform through a pair of 212 mm rods. The platform translates along X, Y, and Z. Set the arm angles to 45°, 25°, and 25° to see the platform move sideways and down while all six rods keep their length. At 70°, −30°, and −30°, the sphere intersection lies outside the supported suspended configuration, which requires the platform to sit below the base and all three elbows.

![Delta platform with three driven arms, three pairs of rods, and the Record Position button](assets/studio-delta.png)

### Stewart platform

Adjust X, Y, Z, roll, pitch, and yaw. The results panel shows the required distance between the two attachment points of each leg. At the neutral pose, all six legs measure approximately 266.4 mm. Set Z to 280 mm and both roll and pitch to 30° to inspect the requested pose and see which legs fall outside their 210–320 mm stroke.

![Tilted Stewart platform with all six legs within stroke and the Record Position button visible](assets/studio-stewart.png)

The **Loop Closure Exercise (闭环误差练习)** uses an explicit branch model with fixed base stations to show how different branch displacements affect the fitting residual. A dashed outline marks the fitted platform when the residual exceeds the tolerance.

All four modes export JSON reports. In the Delta report, `rodLengthMm` is the nominal rod length. The `rods` field groups the two rods in each of the three branches and reports their measured `lengthMm` and `absoluteErrorMm`. For an invalid pose, `rods` is `null`. The legacy `rodsMm` field still contains pairs of absolute errors, with `null` for each unavailable branch.

CSV exports contain sampled reachable positions for the serial arm, Delta robot, or Stewart platform, or the endpoints of synchronized travel for the loop closure exercise. For Delta, the workbench samples the three drive angles and keeps supported suspended configurations. For Stewart, it holds roll, pitch, and yaw fixed and samples XYZ positions where all six legs stay within stroke. The workbench checks geometry and stroke limits. Collision and dynamics are outside its scope.

Click **Record Position (记录当前位置)** and adjust the same mechanism to compare the change along each axis and the straight-line displacement. On mobile, use **View Pose (查看位姿)** and **Adjust Mechanism (调节机构)** to move between the panels.

### Particle interaction

Turn on **Particle Mode (粒子模式)** in the 3D view toolbar to inspect the current configuration of the serial arm, Delta robot, Stewart platform, or loop closure exercise. Click the particles or use **Highlight Part (高亮部件)** to select a part, then click **Isolate Part (仅看此件)** to hide all other parts for focused explanation. Hidden parts are excluded from canvas hit-testing so they cannot be selected by mistake, and **Restore Full Machine (恢复整机)** brings back the full assembly while keeping the current part selection, camera angle, explosion state, and section cut. Use **Explode (拆解)** and **Reassemble (聚合)** to compare part positions while keeping joint and platform controls active.

Use **Style (样式)** to switch among three distinct visual presentations: **Surface Particles (表面粒子)** combines camera-depth shading, surface-normal lighting, and dark silhouette backing so overlapping front and rear parts stay clearly separated; **Engineering Blueprint (工程蓝图)** draws solid front CAD edges, dashed hidden lines, sparse stipple, and part-center crosshairs; **Nebula Particles (星云粒子)** renders additive glowing halos and bright starlight cores.

Enable **Section (剖切)**, choose X, Y, or Z, and move the slider or click **Auto Scan (自动扫描)** to sweep the cutting plane. The base-frame readout and gold section edges update together. The assembled view shows a shared cutting frame. In the exploded view, each section edge follows its part. Click **Pause Scan (暂停扫描)** or move the **Section Position (剖切位置)** slider to take over manually. Use **Reverse Kept Side (反向保留)** to inspect the opposite side. Scanning stops when you switch mechanisms, close sectioning, or leave particle mode.

Click **Six-Leg Section Demo (六支链剖切示例)** in the Stewart panel or section bar to load a tilted pose (`X = 20 mm, Y = −15 mm, Z = 250 mm`, roll `15°`, pitch `−12°`, yaw `18°`) and sweep a Z section across all six legs. Both views depict each actuator with a fixed 168 mm barrel and an extending piston rod. Starting the demo with the keyboard moves focus to **Pause Scan**.

Drag or use the arrow keys to rotate the view. Zoom with the mouse wheel or **− / +**. Particle mode works offline. Exploding, isolating a part, and section scanning affect the particle display only—pose readouts, JSON reports, and CSV workspace exports always evaluate the complete mechanism. Return to the regular view to inspect the reachable workspace. The explode, part isolation, and dynamic sectioning interactions draw inspiration from [MechLab](https://github.com/zxy041013/mech-particle-lab).

### Mechanism references

- The serial arm's joints and links draw on the Panda arm. [MoveIt Panda diagrams](https://moveit.picknik.ai/humble/doc/tutorials/quickstart_in_rviz/quickstart_in_rviz_tutorial.html) · [Panda model in MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/main/franka_emika_panda)
- The Delta robot uses overhead driven arms and pairs of fixed-length rods. The Stewart platform computes six leg lengths from a requested pose. [ABB Delta product images](https://one.robotics.abb.com/en/robots/p/IRB-360) · [MathWorks Stewart platform model](https://www.mathworks.com/help/sm/ug/stewart-platform.html) · [Gazebo closed-loop four-bar example](https://get.gazebosim.org/tutorials?tut=kinematic_loop)

## Inverse Kinematics Lab

Drag the target on the main page and compare joint angles and playback eligibility for solutions A and B. On narrow screens, use **Compare A/B (比较 A/B)** and **Back to Target View (返回目标图)**. Hover over a column in the full transformation matrix or Jacobian to see what it represents.

Expand **Trajectory Validation, Speed Curves and Joint Limits (轨迹验证、速度曲线与关节限位)** to change playback speed, loop the motion, plot joint angles, angular velocities or accelerations, adjust limits, and export reports. **Overlay Linear Interpolation (叠加直线插补)** adds a sampled MoveL path for comparison. Playback uses joint-space interpolation. The linear path check covers only the sampled points.

Use **View in 3D (在三维机构工作台查看当前构型)** to transfer link lengths, axes, and angles. On the return trip, the IK lab imports up to the first six revolute joints, skips prismatic joints, and solves again using the lab's joint limits.

The planar two-joint arm enables **Auto-Select Solution (自动选解)** by default. It switches branches when the current solution exceeds a joint limit and the other branch is within limits. Click **Solution A (解 A)** or **Solution B (解 B)** to keep that elbow configuration. Click **Auto-Select Solution (自动选解)** to resume automatic switching.

The reachable workspace is visible by default. A planar single-joint arm traces an exact arc within its joint limits, or a single point when locked. For the planar two-joint arm, the blue region shows where at least one inverse kinematics branch satisfies the current joint limits. Trajectory playback also checks the starting pose against those limits. The caption gives the radial span, while the drawing shows the reachable directions. The gray dashed curves show the geometric boundaries under full rotation. Planar arms with three or more joints and spatial XYZ models use forward-kinematics samples within joint limits. The spatial view shows these points in axonometric projection.

| Example | What to try |
| --- | --- |
| Normal pick and place | Click **Play Trajectory (回放轨迹)** to watch the motion from the starting joint angles to the target pose. Drag the progress slider to inspect the end-effector position at any time. |
| Joint limit exceeded | Inspect the target solution and the joints outside their limits. Playback is disabled for that solution. Switch between A and B to compare them. |
| Unreachable target | Compare the target with the geometric workspace. Open **View Calculations and Matrices (查看计算过程与矩阵)** to check the reachable radius and the forward kinematics and Jacobian at the starting pose. |

![A/B inverse kinematics comparison and joint-limited workspace arcs for a planar two-joint arm](assets/trajectory.png)

![Projected end-effector samples for the current spatial joint axes and limits](assets/trajectory-spatial.png)

The planar two-joint arm uses an analytical solution based on the law of cosines. Other models use damped least squares to solve for end-effector position. The numerical solver prioritizes solutions within the joint limits. While dragging, it starts from the last pose that passed the limit check when one is available. A geometrically unreachable target and a numerical solve that failed to converge have separate statuses.

When two links of equal length fold to the origin, the geometry has infinitely many solutions. Joint-limit checks distinguish zero, one, or a continuous range of valid poses. The validation report records these cases as `none`, `one`, or `continuous` in `legalPoses`.

Playback interpolates in joint space and checks the configured angle limits. Collision, dynamics, and real hardware control are outside the scope of the simulation. The 3D workbench's loop closure exercise exports travel endpoints when the branches can move vertically in sync while satisfying the closure constraint.

## Local tests

```sh
node --test
```

The tests cover serial poses, trajectory limits, loop closure error, fixed-length Delta rods, Stewart leg stroke, particle depth attributes and isolated part picking, three-axis sectioning, and reciprocating scan bounds.
