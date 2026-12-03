# Inovo Scan Simulation – ROS 2 + RViz

ROS 2 version of the Inovo 990 mm digital twin. The arm is mounted on a table,
with or without a **Polyga Compact S1** structured-light scanner on its
flange, and runs one of three scan paths in **RViz**:

- **Hemisphere** – a dome of viewpoints around an object, always aimed at
  its centre
- **Expanding square** – a square spiral growing outwards, looking down
- **Spiral** – an Archimedean spiral outwards, looking down

It is a direct port of the Python (Robotics Toolbox + Swift) simulation in
this repo. It uses the same planning rules, table collision checks and
comparison metrics, so results from the two can be compared side by side. It
was developed and tested on **[The Construct](https://app.theconstructsim.com)**
(ROS 2 Humble) and needs no MoveIt or extra installs.

<p align="center">
  <img src="docs/images/inovo_ros2_hemisphere.png" alt="Hemisphere scan with the Polyga scanner in RViz" width="720">
  <br><em>Hemisphere scan with the Polyga Compact S1: rings of viewpoints (blue) around the object (yellow) on the table</em>
</p>

---

## Contents

- [Features](#features)
- [Running on The Construct](#running-on-the-construct)
- [Launch options](#launch-options)
- [The three scan paths](#the-three-scan-paths)
- [Comparing with and without the scanner](#comparing-with-and-without-the-scanner)
- [How it works](#how-it-works)
- [Package layout](#package-layout)
- [Python vs ROS 2](#python-vs-ros-2)
- [Troubleshooting](#troubleshooting)
- [Known limitations](#known-limitations)

---

## Features

- 🤖 **Textured Inovo 990 mm arm** loaded from its URDF, shown in RViz via
  `robot_state_publisher`
- 📷 **Polyga Compact scanner** added to the URDF: adapter plate, housing,
  two camera lenses, projector, a green beam to the focus point, and a
  `scanner_tcp` frame at the 220 mm working distance. Other Compact models
  can be selected.
- 🪑 **Table** (1.6 × 1.2 m) built into the robot description, with the
  robot base at the origin on the table top
- 🧭 **IK along each path** with damped least squares in numpy, seeded
  from the previous pose for smooth motion
- 🚧 **Table collision checking.** Every arm link stays ≥ 7 cm above the
  table, the scanner housing ≥ 2 cm, and the elbow stays above the shoulder.
- 📊 **Comparison metrics** saved to CSV for every run, with or without the
  scanner
- 🔵 **RViz markers** for waypoints, the path line, the centre point and the
  scanned object

---

## Running on The Construct

### 1. Create a rosject
1. Sign in at <https://app.theconstructsim.com>.
2. Open **My Rosjects → Create a new rosject**.
3. Choose **ROS 2 Humble**, give it a name (e.g. `inovo_scan_sim`), click
   **Create**, then **RUN**.

### 2. Open the Code Editor and a Web Shell
Use the toolbar at the bottom of the screen to open:
- the **Code Editor**, a file tree like VS Code
- a **Web Shell**, a terminal

### 3. Upload the package
Drag `inovo_scan_sim.zip` onto the `ros2_ws/src` folder in the Code
Editor, or right-click `src` and choose **Upload**. Then, in the Web Shell:

```bash
cd ~/ros2_ws/src
unzip inovo_scan_sim.zip
rm inovo_scan_sim.zip
```

If `unzip` isn't installed, use `python3 -m zipfile -e inovo_scan_sim.zip .`
instead.

To get it from GitHub instead:
```bash
cd ~ && git clone https://github.com/<your-user>/<your-repo>.git
cp -r <your-repo>/ros2_ws/src/inovo_scan_sim ~/ros2_ws/src/
```

### 4. Build
```bash
cd ~/ros2_ws
colcon build --packages-select inovo_scan_sim
source install/setup.bash
```
The build should end with `Summary: 1 package finished`.

> ⚠️ **Don't use `--symlink-install`** on The Construct. It fails with
> `error: option --editable not recognized`. If you've already hit that
> error, clear the failed build first:
> ```bash
> rm -rf build/inovo_scan_sim install/inovo_scan_sim
> ```
> Without symlink install, **rebuild after editing any file** in the package,
> including `config/scan_paths.yaml`.

Run `source ~/ros2_ws/install/setup.bash` in **every new Web Shell**.

### 5. Launch
```bash
ros2 launch inovo_scan_sim scan_sim.launch.py path:=hemisphere scanner:=true
```
The shell prints the IK result and a run summary, then `Playing … frames`.

### 6. Watch in RViz
Open the **Graphical Tools** window (the monitor icon on the bottom
toolbar). RViz opens there with the arm, table, scanner and markers already
set up:
- left-drag to rotate the view
- scroll to zoom
- middle-drag (or Shift + left-drag) to pan

Press **Ctrl+C** in the launch shell before starting another run.

---

## Launch options

```bash
ros2 launch inovo_scan_sim scan_sim.launch.py path:=<path> scanner:=<true|false> [options]
```

| Argument | Values | Default |
|---|---|---|
| `path` | `hemisphere`, `square`, `spiral` | `hemisphere` |
| `scanner` | `true` = Polyga scanner fitted, `false` = bare flange | `true` |
| `scanner_model` | `"Compact S1"`, `"Compact C210"`, `"Compact L6"`, `"Compact C506"`, `"Compact C504"` | `"Compact S1"` |
| `loop` | `true` = repeat the motion back and forth | `false` |
| `rviz` | `false` = run without opening RViz | `true` |

Examples:
```bash
ros2 launch inovo_scan_sim scan_sim.launch.py path:=square scanner:=true loop:=true
ros2 launch inovo_scan_sim scan_sim.launch.py path:=spiral scanner:=false
ros2 launch inovo_scan_sim scan_sim.launch.py scanner_model:="Compact C210"
```

Path sizes, positions and point counts are set in
`config/scan_paths.yaml`. Rebuild after editing it.

---

## The three scan paths

### Hemisphere
The scanner moves over four rings of viewpoints (10°, 30°, 50° and 70°
above horizontal) over a 180° sweep around the object, then finishes with a
top-down view. Every view is aimed at the same point, 10 cm up the object,
from the scanner's 220 mm working distance. The scanner stays level, with
the cameras side by side, and each ring runs the opposite way to the one
before so the arm never has to jump back across.

*(Image at the top of this page.)*

### Expanding square
A square spiral grows outwards from the centre point: each pair of sides is
3 cm longer than the last, for 14 sides in total. The scanner looks straight
down at a flat sample on the table.

<p align="center">
  <img src="docs/images/inovo_ros2_square.png" alt="Expanding square scan with the Polyga scanner in RViz" width="720">
  <br><em>Expanding square: the scanner traces the square spiral (blue), looking straight down, with the green beam showing its focus point</em>
</p>

### Spiral
An Archimedean spiral of 4 turns runs outwards to a 20 cm radius, looking
straight down. Set `rise_per_turn` in `config/scan_paths.yaml` to turn it
into a rising cone.

<p align="center">
  <img src="docs/images/inovo_ros2_spiral.png" alt="Spiral scan with the Polyga scanner in RViz" width="720">
  <br><em>Spiral: 300 waypoints in a 4-turn spiral, scanner looking straight down</em>
</p>

---

## Comparing with and without the scanner

Each path can run with the scanner (`scanner:=true`) or with a bare flange
(`scanner:=false`):

| | Bare flange | With scanner |
|---|---|---|
| Planned point | The flange itself | The scanner's focus point, 388 mm out from the flange (10 mm plate + 158 mm housing + 220 mm working distance) |
| Collision check | Arm links vs table | Arm links **and** all 8 scanner corners vs table |
| Visual | Arm only | Arm + scanner model + focus beam |

### Run all six without RViz
```bash
source ~/ros2_ws/install/setup.bash
for p in hemisphere square spiral; do
  for s in false true; do
    ros2 run inovo_scan_sim scan_path --ros-args -p path:=$p -p scanner:=$s -p plan_only:=true
  done
done
```

Results are saved in `~/ros2_ws/scan_results/`:
- `comparison_results.csv` – one row per run
- `<run>_joint_angles.csv` – waypoint joint angles in degrees

To download them, right-click a file in the Code Editor and choose
**Download**.

### Metrics recorded

| Column | Meaning |
|---|---|
| `waypoints_reached` / `skipped` / `reach_rate_%` | How many waypoints had a valid, collision-free IK solution |
| `ik_time_s`, `ik_attempts` | Planning effort |
| `motion_time_s` | Playback time at a 0.8 rad/s joint speed limit |
| `total_joint_travel_deg` | Sum of all joint movement |
| `max_joint_step_deg` | Largest joint change between neighbouring waypoints |
| `viewpoint_path_length_m` | Distance travelled by the scanner lenses, or by the flange with no scanner |
| `flange_path_length_m` | Distance travelled by the robot flange |
| `min_arm_gap_to_table_mm` / `min_tool_gap_to_table_mm` | Closest approach to the table |
| `frames_too_close_to_table` | Animation frames that break the clearance rules (should be 0) |

### Example results (default settings)

| Run | Waypoints reached | Total joint travel | Max joint step | Flange path | Min scanner gap to table |
|---|---|---|---|---|---|
| Hemisphere – bare flange | 77 / 77 | 2,016° | 39.6° | 2.06 m | – |
| Hemisphere – scanner | 77 / 77 | 2,487° | 23.7° | 3.99 m | 109 mm |
| Square – bare flange | 169 / 169 | 737° | 1.6° | 1.68 m | – |
| Square – scanner | 169 / 169 | 720° | 1.6° | 1.68 m | 220 mm |
| Spiral – bare flange | 300 / 300 | 1,109° | 3.1° | 2.53 m | – |
| Spiral – scanner | 300 / 300 | 1,098° | 3.1° | 2.53 m | 220 mm |

These match the Python version exactly. IK times depend on the computer, so
they are not included here.

**What the numbers show**
- **Hemisphere:** fitting the scanner almost doubles the flange path
  (2.06 m to 3.99 m) and adds about 23% more joint travel. Holding the
  scanner at its working distance means the wrist has to swing a 388 mm
  lever arm around the object.
- **Square and spiral:** the scanner looks straight down, so it only lifts
  the whole arm by a constant height. The motion is almost identical either
  way.

---

## How it works

```
             launch/scan_sim.launch.py
                       │
     ┌─────────────────┼────────────────────────┐
     ▼                 ▼                        ▼
robot_state_publisher  scan_path_node           rviz2
 (URDF from             1. build the path        (RobotModel +
  description.py)       2. IK for each waypoint   MarkerArray,
     ▲                  3. table collision check  fixed frame "world")
     │                  4. save metrics to CSV
     │  /joint_states   5. play back at 20 Hz
     └──────────────────┘
                        └── /scan_markers ──► rviz2
```

1. **`description.py`** builds the URDF: the Inovo arm, plus the table,
   plus (optionally) the scanner links and the `scanner_tcp` frame. The
   launch file and the planner both use it, so RViz and the planner always
   agree on the geometry.
2. **`paths.py`** generates the target poses. Bare flange: the flange
   points at the target. Scanner: the focus point sits on the target, looking
   in the required direction.
3. **`planner.py`** converts each scanner pose to the flange pose it
   needs, then solves IK starting from the previous solution. If that answer
   would hit the table, it retries from nearby starting guesses and keeps the
   valid answer closest to the previous pose.
4. **`kinematics.py`** reads the joint chain from the URDF and does the
   forward kinematics, Jacobian and damped least-squares IK in numpy.
5. **`scan_path_node.py`** interpolates between waypoints in joint space at
   a 0.8 rad/s joint speed limit and publishes `/joint_states` every 50 ms.
   `robot_state_publisher` turns those into TF, which moves the model in RViz.

---

## Package layout

```
inovo_scan_sim/
├── launch/scan_sim.launch.py     # robot_state_publisher + planner node + RViz
├── config/scan_paths.yaml        # path settings
├── rviz/scan_sim.rviz            # RobotModel + ScanMarkers, fixed frame "world"
├── urdf/inovo_990mm.urdf         # Inovo arm with package:// mesh paths
├── meshes/visual/                # .dae meshes + textures
├── meshes/collision/             # J5_collision.stl
├── docs/images/                  # screenshots used in this README
├── inovo_scan_sim/
│   ├── description.py            # URDF builder: arm + table (+ scanner)
│   ├── kinematics.py             # FK, Jacobian, damped least-squares IK
│   ├── planner.py                # tools, collision checks, path IK, metrics
│   ├── paths.py                  # hemisphere / square / spiral generators
│   └── scan_path_node.py         # ROS 2 node
├── package.xml
├── setup.py
└── setup.cfg
```

---

## Python vs ROS 2

| | Python (Robotics Toolbox) | ROS 2 (this package) |
|---|---|---|
| Robot model | `rtb.Robot.URDF` | URDF via `robot_state_publisher` |
| IK | `ikine_LM` | `kinematics.Chain.ik` (numpy damped least squares) |
| Scanner and table | Swift shapes moved every frame | Links in the URDF (real TF frames) |
| Visualisation | Swift in the web browser | RViz |
| Choosing a run | `sim_*.py` / `sim_*_scanner.py` | `path:=…` and `scanner:=true/false` |
| Path settings | Top of each script | `config/scan_paths.yaml` |
| Results | `comparison_results.csv` | `~/ros2_ws/scan_results/comparison_results.csv` (adds a `platform` column) |
| Runs on | Windows / macOS / Linux with Python | Any ROS 2 Humble/Jazzy install, e.g. The Construct |

---

## Troubleshooting

| Problem | Fix |
|---|---|
| `error: option --editable not recognized` | Build without `--symlink-install` (see [Build](#4-build)) |
| `Package 'inovo_scan_sim' not found` | Run `source ~/ros2_ws/install/setup.bash` in this shell |
| RViz shows a grid but no robot | Wait a second for planning to finish. Check `ros2 topic hz /joint_states` |
| Robot is grey, without textures | Rebuild so the meshes are installed, then source again |
| Can't see RViz | It opens in **Graphical Tools**, not the Web Shell |
| Changed `scan_paths.yaml` but nothing changed | Rebuild, source, relaunch |
| Some waypoints skipped | They are out of reach or would hit the table. Move the path closer, or raise it |

---

## Known limitations

- The table is treated as an endless flat surface. Neither the arm nor the
  scanner is checked against the scanned object, only against the table.
- The scanner is modelled as mounted in line with the flange. Swap in your
  hand–eye calibration transform for an exact digital twin.
- Joint angles follow the URDF's zero positions. Check them against the real
  controller with one slow move before running a path on hardware.
- This is kinematic playback for visualisation. There is no dynamics or
  MoveIt motion planning.
