# Optimising Robot Scanning Strategy Based on Digital Simulation

> Adaptive robotic 3D scanning of metal surfaces: a scan strategy that changes with the material, modelled in **ROS 2 + MoveIt** (Python & C++) and compared against the original **MATLAB** implementation.

![ROS 2](https://img.shields.io/badge/ROS%202-MoveIt-22314E?logo=ros)
![Python](https://img.shields.io/badge/Python-3-3776AB?logo=python&logoColor=white)
![C++](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus)
![MATLAB](https://img.shields.io/badge/MATLAB-Robotics%20System%20Toolbox-0076A8)

This repository turns my research on **robot-mounted 3D scanning** into a fully modelled robot cell. The work was first built in MATLAB, then moved to ROS 2 with MoveIt. Both versions are included so you can compare what each software stack can do. A lightweight **Python simulation** (no MATLAB or ROS needed) is also included for quickly previewing scan paths, along with a **ROS 2 + RViz scan simulation** of the arm with the Polyga scanner, which runs in the browser on [The Construct](https://app.theconstructsim.com).

The work was presented as a poster at the **3D Metrology Conference (3DMC) 2024**:

**Optimising Robot Scanning Strategy Based on Digital Simulation**
*Prabjeet Kaur Gill*
Intelligent Automation Centre, Loughborough University

---

## Table of Contents

- [Overview](#overview)
- [Key Features](#key-features)
- [System Components](#system-components)
- [Methodology](#methodology)
  - [1. Robot Modelling (URDF / XACRO)](#1-robot-modelling-urdf--xacro)
  - [2. Hand–Eye Calibration](#2-handeye-calibration)
  - [3. Path Planning & Inverse Kinematics](#3-path-planning--inverse-kinematics)
  - [4. Scanner Configuration (Polyga SDK)](#4-scanner-configuration-polyga-sdk)
  - [5. Scanning, Alignment & Merging](#5-scanning-alignment--merging)
  - [6. Material-Aware Scan Strategy](#6-material-aware-scan-strategy)
- [Sample Characterisation](#sample-characterisation)
- [Results](#results)
- [Python Simulation](#python-simulation)
- [ROS 2 Scan Simulation (RViz)](#ros-2-scan-simulation-rviz)
- [MATLAB vs ROS 2 vs Python](#matlab-vs-ros-2-vs-python)
- [Repository Structure](#repository-structure)
- [Getting Started](#getting-started)
- [Future Work](#future-work)
- [Acknowledgements](#acknowledgements)
- [Contact](#contact)

---

## Overview

Structured-light scanners have trouble with metal. On a **shiny, mirror-like finish**, specular reflection blinds parts of the image, so a single viewpoint leaves holes and noise in the point cloud. **Dull or matte finishes** scan cleanly from far fewer viewpoints.

This project uses a robot arm to move a **Polyga V1** structured-light scanner around the sample. A **simulated digital twin** plans the scan, and the scan strategy is adjusted to the surface finish:

- **Shiny or reflective surfaces** get more viewpoints. The extra images cover the regions lost to self-blinding.
- **Dull surfaces** get fewer viewpoints, which keeps scan time and data volume down without losing coverage.

The individual scans are aligned, segmented and layered into one complete point cloud of each sample.

---

## Key Features

- 🤖 **Custom URDF/XACRO model** of the **Inovo robot arm** (`inovoRobot`) and the **Polyga V1 scanner**
- 🧭 **ROS 2 + MoveIt** motion planning, visualised in RViz
- 🔁 **MATLAB reference implementation** for side-by-side comparison
- 🎯 **Hand–eye calibration** with AR-tag markers (MATLAB, with a ROS proof of concept)
- 📐 **Inverse-kinematics path planning** and simulation of scan waypoints
- 📷 **Default Polyga SDK scan profile** (shutter mode, brightness, filtering)
- ☁️ **Point cloud alignment and merging** with CloudCompare
- 🧠 **Material-aware scan planning**: number of scans chosen by surface finish
- 🛰️ **ROS 2 + RViz scan simulation** (`inovo_scan_sim`): hemisphere, expanding-square and spiral paths, with or without the scanner, with table collision checking, runnable on The Construct

---

## System Components

| Component | Role |
|---|---|
| **Inovo robot arm** (`inovoRobot`) | Positions the scanner at each planned waypoint |
| **Polyga V1 scanner** + **Polyga SDK** | Captures structured-light 3D scans |
| **ROS 2** | Robot description, communication and control |
| **MoveIt** | Motion planning, IK and the planning scene |
| **MATLAB** (Robotics System Toolbox) | Original simulation, IK and path planning |
| **Python / C++** | ROS 2 nodes, scan control and scan-strategy logic |
| **CloudCompare** | Point cloud registration, segmentation and merging |
| **AR tags** | Fiducial markers for hand–eye calibration |

---

## Methodology

### 1. Robot Modelling (URDF / XACRO)

I wrote my own **URDF model of the Inovo arm** (`inovoRobot`) and a **XACRO model of the Polyga V1 scanner** as the end effector. The same description loads in both **MATLAB** and **ROS 2**, so both environments simulate the same robot.

<p align="center">
  <img src="images/urdf_matlab.png" alt="URDF model of the Inovo arm loaded in MATLAB" height="340">
  &nbsp;&nbsp;
  <img src="images/urdf_ros.png" alt="URDF model of the Inovo arm loaded in ROS RViz" height="340">
  <br><em>The custom Inovo URDF loaded in MATLAB (left) and ROS/RViz (right)</em>
</p>

### 2. Hand–Eye Calibration

To turn scanner data into the robot's frame, the transform between the robot flange and the scanner has to be known. It was estimated by observing **AR tags** from several robot poses and comparing each estimated tag location against the mean frame.

- **Calibration error:** **4.92 mm / 0.47°** (AR-tag location compared with the mean frame)

<p align="center">
  <img src="images/hand_eye_calibration.png" alt="Hand-eye calibration AR tag frames in MATLAB" width="400">
  <br><em>Fig 1: Hand–eye calibration in MATLAB, showing the hand, camera and AR-tag frames estimated from each pose</em>
</p>

### 3. Path Planning & Inverse Kinematics

Scan waypoints are generated around the sample, and inverse kinematics finds a joint configuration for each one. The trajectory is simulated before it runs on the real robot, so reachability and collisions are checked in the digital twin first.

<p align="center">
  <img src="images/path_planning_matlab.png" alt="MATLAB path planning" width="360">
  &nbsp;&nbsp;
  <img src="images/ik_simulation.png" alt="IK simulation of scan pose" width="420">
  <br><em>Fig 2: MATLAB path planning, with the planned end-effector path in red (left), and IK simulation of a scan pose above the sample on the table (right)</em>
</p>

The repository also includes the **basic movement file** used to generate the scans.

### 4. Scanner Configuration (Polyga SDK)

Using the **Polyga SDK**, I set up a **default scan profile** so every capture is consistent. It covers:

- **Shutter mode**
- **Brightness**
- **Filtering modes**

This profile is the baseline, and the material-aware strategy builds on it.

### 5. Scanning, Alignment & Merging

Test scans were taken on the **physical robot**. **CloudCompare** was used to:

1. Import the individual scans from each waypoint
2. **Align** them into a common frame
3. **Segment** the sample from the background
4. **Layer and merge** them into one complete point cloud

Comparing the images and point clouds from each scan showed clear differences between material finishes.

### 6. Material-Aware Scan Strategy

The code applies **deterministic rules** to the scan plan, based on how each surface behaves under the scanner:

| Surface finish | Scanner behaviour | Strategy |
|---|---|---|
| **Shiny / mirror** | Specular reflection causes self-blinding and data gaps | **More** scans and viewpoints to fill missing regions |
| **Dull / matte** | Diffuse reflection gives clean captures | **Fewer** scans, so it is faster with the same coverage |

```text
if material is reflective:
    add viewpoints → capture occluded / blinded regions
else (dull):
    reduce viewpoints → minimise scan time and redundant data
```

---

## Sample Characterisation

To link scan quality to surface finish, the samples were measured for **flatness and roughness**. Example: the **mirror-finish sample** (`5x_mirror_10x10`), levelled (LSPL), Gaussian L-filter λc = 0.8 mm.

| Standard | Parameter | Value |
|---|---|---|
| ISO 25178 (areal) | Sq | 0.05209 µm |
| ISO 25178 (areal) | Sa | 0.03764 µm |
| ISO 21920 (profile) | Rq | 29.09 nm |
| ISO 21920 (profile) | Ra | 21.28 nm |

<p align="center">
  <img src="images/sample_characterisation.png" alt="Flatness and roughness testing of the mirror sample" width="480">
  <br><em>Height maps (raw and levelled), roughness parameters and extracted profile for the mirror sample</em>
</p>

<p align="center">
  <img src="images/sample_surface_3d.png" alt="3D surface of the levelled mirror sample" width="400">
  <br><em>3D view of the levelled mirror-sample surface</em>
</p>

---

## Results

On the **mirror-finish sample**, the optimised strategy gave a merged point cloud comparable to the one built from **all waypoints**, with fewer scans.

<p align="center">
  <img src="images/mirror_pre_optimisation.png" alt="Pre-optimisation merged point cloud" height="270">
  &nbsp;&nbsp;
  <img src="images/mirror_post_optimisation.png" alt="Post-optimisation merged point cloud" height="270">
  <br><em>Fig 3 (left): Aligned and segmented point cloud before optimisation, all waypoints<br>
  Fig 4 (right): Aligned and segmented point cloud after optimisation</em>
</p>

---

## Python Simulation

> 📂 Full details, setup and development log: **[`python_sim/README.md`](python_sim/)**

A free, open-source version of the MATLAB simulation, built with the [Robotics Toolbox for Python](https://github.com/petercorke/robotics-toolbox-python) and the [Swift](https://github.com/jhavl/swift) browser viewer. It loads the same Inovo URDF with its real meshes and runs on any PC with Python, with no MATLAB licence or ROS install needed.

It plans and animates three scan paths:

| Script | Path | Scanner orientation |
|---|---|---|
| `sim_hemisphere.py` | Rings of viewpoints over a dome around the sample, rising from 10° to 70°, plus a top view | Always aimed at the sample centre |
| `sim_expanding_square.py` | Square spiral growing outwards | Straight down |
| `sim_spiral.py` | Archimedean spiral, optionally climbing | Straight down |

Main features:

- **Inverse kinematics along the path.** Each solve is seeded with the previous pose, so the arm moves smoothly between viewpoints.
- **Table collision checking.** Every link stays at least 7 cm above the table the robot is mounted on, and the elbow is kept above the shoulder so the arm works from above.
- **3D animation** of the robot, the table and the sample, with markers on every waypoint.
- **Joint angles exported to CSV** (degrees), in the same format as the waypoint arrays used on the real robot.

```bash
py -m pip install roboticstoolbox-python swift-sim
cd python_sim
python sim_hemisphere.py
```

---

## ROS 2 Scan Simulation (RViz)

> 📂 Full details, setup on The Construct and results: **[`ros2_ws/src/inovo_scan_sim/README.md`](ros2_ws/src/inovo_scan_sim/)**

A ROS 2 port of the Python simulation. The Inovo arm is mounted on a table, with or without the **Polyga Compact S1** scanner on its flange, and runs one of three scan paths in **RViz**. It uses the same planning rules, table collision checks and comparison metrics as the Python version, and gives identical results. IK is plain numpy, read from the URDF, so it needs **no MoveIt or extra installs**. It was developed and tested on **[The Construct](https://app.theconstructsim.com)** (ROS 2 Humble) and also works on Jazzy.

<p align="center">
  <img src="ros2_ws/src/inovo_scan_sim/images/inovo_ros2_hemisphere.png" alt="Hemisphere scan with the Polyga scanner in RViz" width="620">
  <br><em>Hemisphere scan in RViz: rings of viewpoints (blue) around the sample (yellow), with the scanner held at its 220 mm working distance</em>
</p>

<p align="center">
  <img src="ros2_ws/src/inovo_scan_sim/images/inovo_ros2_square.png" alt="Expanding square scan in RViz" height="260">
  &nbsp;&nbsp;
  <img src="ros2_ws/src/inovo_scan_sim/images/inovo_ros2_spiral.png" alt="Spiral scan in RViz" height="260">
  <br><em>Expanding square (left) and spiral (right), with the scanner looking straight down at a flat sample</em>
</p>

Main features:

- **Scanner in the robot description.** The Polyga housing, lenses, projector and focus beam are URDF links, with a `scanner_tcp` frame at the focus point. The table is part of the model too.
- **Paths planned for the scanner's focus point.** The planner works out the flange pose needed to hold the scanner at its working distance and viewing direction.
- **Table collision checking** for the arm (≥ 7 cm clearance) and all 8 scanner corners (≥ 2 cm), plus an elbow-up rule.
- **With / without scanner comparison.** Every run adds a row of metrics to `comparison_results.csv`: reach rate, joint travel, largest joint step, flange path length and clearances.

| Launch argument | Values |
|---|---|
| `path` | `hemisphere`, `square`, `spiral` |
| `scanner` | `true` (Polyga fitted) / `false` (bare flange) |
| `scanner_model` | `"Compact S1"` (default), `"Compact C210"`, `"Compact L6"`, … |
| `loop` | `true` to repeat the motion |

```bash
cd ~/ros2_ws
colcon build --packages-select inovo_scan_sim
source install/setup.bash
ros2 launch inovo_scan_sim scan_sim.launch.py path:=hemisphere scanner:=true
```

On The Construct, RViz opens in the **Graphical Tools** window.

**Effect of the scanner (hemisphere path):** fitting the scanner almost doubles the flange path (2.06 m → 3.99 m) and adds about 23% more joint travel. Holding the scanner at its working distance means the wrist has to swing a 388 mm lever arm around the sample. For the downward-looking square and spiral paths, the motion is almost identical with or without the scanner.

---

## MATLAB vs ROS 2 vs Python

All three implementations are kept so the differences are easy to see:

| | MATLAB | ROS 2 + MoveIt | ROS 2 scan sim (`inovo_scan_sim`) | Python (Robotics Toolbox) |
|---|---|---|---|---|
| **Purpose** | Quick prototyping and analysis | Full robot modelling and real-world deployment | Scan-path simulation in RViz, with or without the scanner | Free, lightweight path preview |
| **Robot model** | Imported URDF | URDF/XACRO with `robot_description` | URDF + table + Polyga scanner links, via `robot_state_publisher` | Same URDF, loaded with its meshes |
| **IK / planning** | Robotics System Toolbox IK, scripted paths | MoveIt planners, planning scene, collision checking | Numpy damped least-squares IK along scripted paths, table collision check for arm and scanner | `ikine_LM` IK along scripted paths, table collision check |
| **Visualisation** | MATLAB figures | RViz with the MotionPlanning plugin | RViz (RobotModel + markers) | Swift (in the web browser) |
| **Hardware integration** | Limited | Native ROS 2 interfaces to robot and sensors | Publishes `/joint_states`; exports joint angles | Exports joint angles for the robot scripts |
| **Languages** | MATLAB | Python and C++ | Python | Python |
| **Licence / install** | Paid MATLAB licence | Ubuntu + ROS 2 | Any ROS 2 Humble/Jazzy, including The Construct in the browser | Free, runs on Windows/macOS/Linux |

---

## Repository Structure

> ⚠️ *Update the folder names below to match the repo.*

```text
.
├── matlab/                  # Original MATLAB simulation, IK and path planning
├── ros2_ws/
│   └── src/
│       ├── inovo_description/   # URDF/XACRO for inovoRobot + Polyga V1 scanner
│       ├── inovo_moveit_config/ # MoveIt configuration
│       ├── scan_planner/        # Python/C++ nodes: movement + material-aware strategy
│       └── inovo_scan_sim/      # ROS 2 + RViz scan simulation (with/without scanner)
│           ├── README.md            # Setup on The Construct, results
│           ├── launch/, config/, rviz/, urdf/, meshes/
│           ├── inovo_scan_sim/      # Planner, IK, paths and ROS 2 node
│           └── images/              # RViz screenshots
├── python_sim/              # Python simulation: hemisphere, square and spiral paths
│   ├── README.md                # Setup and development log
│   ├── inovo_sim.py             # Shared IK, table collision and animation code
│   ├── sim_*.py                 # One script per scan path
│   ├── inovo_990mm_fixed.urdf   # Robot model with local mesh paths
│   └── visual/, collision/      # Robot meshes
├── scanner/                 # Polyga SDK default scan settings
├── images/                  # Figures used in this README
└── README.md
```

---

## Getting Started

### Prerequisites

- Ubuntu 22.04 with **ROS 2 Humble**
- **MoveIt 2**
- **MATLAB** with the Robotics System Toolbox (for the MATLAB version)
- **Polyga SDK** (for physical scanning)
- **CloudCompare** (for point cloud processing)

### Build the ROS 2 workspace

```bash
cd ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

### Launch the simulation

```bash
# View the robot model
ros2 launch inovo_description display.launch.py

# Launch MoveIt with RViz
ros2 launch inovo_moveit_config demo.launch.py
```

### Run the ROS 2 scan simulation

See [`ros2_ws/src/inovo_scan_sim/README.md`](ros2_ws/src/inovo_scan_sim/) for the full walkthrough on The Construct. In short:

```bash
cd ~/ros2_ws
colcon build --packages-select inovo_scan_sim
source install/setup.bash
ros2 launch inovo_scan_sim scan_sim.launch.py path:=hemisphere scanner:=true
```

> On The Construct, build this package **without** `--symlink-install`, which fails there with `option --editable not recognized`.

### Run the MATLAB version

Open MATLAB in the `matlab/` folder and run the main path-planning script.

### Run the Python simulation

See [`python_sim/README.md`](python_sim/) for full setup. In short:

```bash
py -m pip install roboticstoolbox-python swift-sim
cd python_sim
python sim_hemisphere.py   # or sim_expanding_square.py / sim_spiral.py
```

---

## Future Work

- **Full ROS hand–eye calibration.** A proof of concept already runs in ROS/MoveIt with my XACRO model of the Polyga V1 scanner (Fig 5).
- **Closed-loop scanning**, where captured data decides the next viewpoint automatically.
- **Automatic material classification** to choose the scan strategy without manual input.
- Extending the strategy to **more surface finishes and complex geometries**.

<p align="center">
  <img src="images/ros_moveit_hand_eye.png" alt="ROS MoveIt hand-eye calibration proof of concept" width="620">
  <br><em>Fig 5: Foundation work for the ROS version, hand–eye calibration proof of concept in MoveIt/RViz</em>
</p>

---

## Acknowledgements

This work was done at the **Intelligent Automation Centre, Loughborough University**, with **Peter Kinnell**, **Wen Claire Guo** and **Sina Akhbari**, and presented at the **3D Metrology Conference 2024**.

---

## Contact

**Prabjeet Kaur Gill**
📧 prabgill243@gmail.com
