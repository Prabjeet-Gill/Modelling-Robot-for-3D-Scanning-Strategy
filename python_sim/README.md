# Inovo 990 mm Robot Arm – Python Simulation

Simulation of an Inovo 6-axis arm (990 mm reach) in Python. Three
demonstration paths – a hemisphere scan, an expanding square and a spiral –
are planned with inverse kinematics, checked against a table the robot is
mounted on, and animated in 3D with the robot's real meshes. Every path can
be run with a bare flange or with a model of the **Polyga Compact S1**
scanner on the flange, and each run records metrics so the two set-ups can be
compared.

The project began as a two-line MATLAB script and was moved to free,
open-source Python tools so it runs without a MATLAB licence.

---

## Quick start

1. Install Python 3.10+ and the packages:
   ```
   py -m pip install roboticstoolbox-python swift-sim
   ```
2. Open the project folder in VS Code.
3. Open one of the movement scripts and click **▶ Run**:

   | Without scanner (bare flange) | With Polyga scanner |
   |---|---|
   | `sim_hemisphere.py` | `sim_hemisphere_scanner.py` |
   | `sim_expanding_square.py` | `sim_expanding_square_scanner.py` |
   | `sim_spiral.py` | `sim_spiral_scanner.py` |

A browser tab opens with the robot, the table and the path. Each run also
writes the waypoint joint angles (degrees) to a `*_joint_angles.csv` file and
adds a row of metrics to `comparison_results.csv`.

---

## Project structure

```
InovoSim/
├── inovo_990mm_fixed.urdf        # Robot model (mesh paths fixed for this folder)
├── urdf-inovo_990mm 1.urdf       # Original URDF, unchanged
├── visual/                       # .dae meshes used for display (+ J6 textures)
├── collision/                    # Collision meshes, incl. J5_collision.stl
├── inovo_sim.py                  # Shared code: tools, IK, table collision, metrics, animation
├── sim_hemisphere.py             # Dome scan around an object (bare flange)
├── sim_hemisphere_scanner.py     # Dome scan with the Polyga scanner
├── sim_expanding_square.py       # Square spiral growing outwards (bare flange)
├── sim_expanding_square_scanner.py
├── sim_spiral.py                 # Archimedean spiral, optionally rising (bare flange)
├── sim_spiral_scanner.py
├── comparison_results.csv        # One row of metrics per run (created on first run)
├── images/                       # Screenshots used in this README
└── robot_sim_inovo.py            # Minimal "load and show" script
```

All sizes are in **metres**, measured from the robot base. Every script has
a **Settings** block at the top for changing the path.

---

## Development log

### Stage 0 – Earlier work (ROS, real robot)
Before this simulation, movements were scripted directly for the real robot
over ROS (`roslibpy` + a custom `motion_lib`):

- `robot_movement_v1–v3.py`, `Robot_Mov_v1.py` – hand-picked joint-angle
  waypoints (degrees) around a hemisphere, played one after another.
- `square_movement.py`, `square_movement_v2.py`, `iterative_square_path.py` –
  Cartesian squares, the last one repeating at 2 mm lower each pass.
- `snake_movement.py` – sine-wave path.
- `sphere_visual.py`, `partial_sphere_visual*.py`, `square_visual.py` –
  matplotlib previews of sphere/cube point clouds with normals pointing at
  the centre.
- `partial_sphere_to_centre_mov_v1.py` – sent the partial-sphere points to
  the robot.

These ideas are the basis of the three simulated paths below.

### Stage 1 – MATLAB to Python
- **Starting point:** `importrobot('urdf-inovo_990mm 1.urdf'); show(robot)`
  in MATLAB's Robotics System Toolbox.
- **Problem:** GNU Octave has no `importrobot`/`show` and no URDF import.
- **Change:** moved to Python with Peter Corke's
  [Robotics Toolbox for Python](https://github.com/petercorke/robotics-toolbox-python),
  which loads URDFs directly and shows them in 3D with the
  [Swift](https://github.com/jhavl/swift) browser viewer. Set up in VS Code.

### Stage 2 – Loading the URDF and meshes
- **Problem:** `PackageNotFoundError: inovo_description`. The URDF refers to
  meshes with ROS-style paths (`package://inovo_description/meshes/prd/...`),
  but the meshes are in local `visual/` and `collision/` folders.
- **Changes:**
  - Created `inovo_990mm_fixed.urdf`, pointing mesh paths at
    `package://inovo_description/visual/...` (and `collision/J5_collision.stl`).
  - Registered the package location in code with
    `xacrodoc.packages.update_package_cache(...)`.
  - Added the missing `J5_collision.stl`.
  - Kept the original URDF unchanged.
- **Note:** a second copy of the URDF had broken XML (missing `>` on the
  `<robot>` tag, a self-closed `<link>` with children, duplicate `world`
  link) and was not used.

### Stage 3 – Showing the robot
- **Problem:** `AttributeError: 'Robot' object has no attribute 'qz'`.
  `qz` only exists on the toolbox's built-in models, not URDF imports.
- **Change:** home pose built as `np.zeros(robot.n)`.
- **Result:** robot loads with 6 revolute joints and displays with meshes.

### Stage 4 – Movement paths
Three separate scripts, sharing code in `inovo_sim.py`:

| Script | Path | Tool orientation |
|---|---|---|
| `sim_hemisphere.py` | Rings at 10°, 30°, 50°, 70° elevation over a 180° sweep, plus a top view; each ring reverses direction | Points at the object's centre |
| `sim_expanding_square.py` | Square spiral, sides growing 1, 1, 2, 2, 3, 3… steps | Straight down |
| `sim_spiral.py` | Archimedean spiral, optional climb per turn | Straight down |

<p align="center">
  <img src="images/python_hemisphere_noscanner.png" alt="Hemisphere path with a bare flange" height="230">
  <img src="images/python_square_noscanner.png" alt="Expanding square path with a bare flange" height="230">
  <img src="images/python_spiral_noscanner.png" alt="Spiral path with a bare flange" height="230">
  <br><em>The three paths with a bare flange (shown with the table and object added in Stages 5–6): hemisphere (left), expanding square (centre) and spiral (right). Blue spheres mark the waypoints, and the red sphere marks the centre.</em>
</p>

**How it works**
- `look_at_pose()` builds a full tool pose with the flange Z axis pointing
  at a target, and a fixed reference axis so the tool does not spin between
  waypoints.
- IK (`ikine_LM`) is seeded with the previous solution, and answers are
  wrapped to the nearest ±2π, so the arm moves smoothly.
- Waypoints are joined by joint-space interpolation with a maximum joint
  speed, then animated in Swift with markers on the waypoints.
- Joint angles are saved to CSV in degrees, matching the format of the
  earlier `robot_movement` scripts.

**Fix to the earlier sphere scripts:** they used
`Rotation.from_rotvec(normal)`, which treats the direction to the centre as a
rotation axis turned by a fixed 1 rad. It does not point the tool at the
centre, which is why every angle in `pointcloud.txt` came out as ±57.30°.
The point at the exact centre also gave `nan`. `look_at_pose()` replaces
this.

**Check:** before writing the scripts, every waypoint was solved with a
separate kinematic model built from the URDF. All points were reachable,
with small joint steps between neighbours.

### Stage 5 – Table collision
The robot base is mounted on a table, and the arm must never pass through it.

- **Collision rule (`is_clear_of_table`)**
  - Every link from the shoulder outwards must stay at least
    `CLEARANCE = 0.07 m` above the table. Points along each link are checked,
    not only the joints.
  - Optional `ELBOW_UP = True`: the elbow must be above the shoulder, so the
    arm always works from above.
- **IK**
  - If the solution nearest the previous pose would hit the table, the IK
    retries from nearby starting guesses and keeps the valid answer closest
    to the previous pose.
  - Waypoints with no safe solution are skipped and listed.
  - Interpolated frames are checked too, with a warning if any come close.
- **Display:** table top (1.6 × 1.2 m) and four legs drawn in Swift.

### Stage 6 – Table-aware paths
- Path heights are set relative to the table top (`HEIGHT_ABOVE_TABLE`,
  `LOOK_AT_HEIGHT`), so they move with `TABLE_TOP_Z`.
- `keep_above_table()` removes points closer than the clearance before IK.
- The hemisphere scan now inspects a visible object (yellow box,
  10 × 10 × 20 cm) on the table.

### Stage 7 – Bug fix: link positions
- **Problem:** every waypoint was rejected and the ready pose was reported as
  hitting the table.
- **Cause:** link positions were taken from `robot.fkine_all()` by list
  position, which does not follow the order of `robot.links` for this model.
- **Fix:** each link's position is now read by name with
  `robot.fkine(q, end=link_name)`. If the ready pose is ever flagged, the
  warning prints each link's height.

### Stage 8 – Polyga scanner on the flange (digital twin)
The scanner used on the real robot was added to the end of the arm, with its
sizes taken from Polyga's published spec sheet.

- **Model:** Polyga Compact S1, 270 × 58 × 158 mm, 2 kg, 220 mm working
  (clearance) distance. Other Compact models (L6, C210, C506, C504) are listed
  in `SCANNER_MODELS` and can be selected by name.
- **Mounting:** in line with the flange, on a 10 mm adapter plate. The
  scanner's focus point (TCP) is therefore 388 mm out along the flange Z axis
  (10 + 158 + 220 mm).
- **Planning for the scanner, not the flange:** `scan_pose()` places the
  focus point on the target and points the scanner along the viewing
  direction. `flange_pose_for()` then works out where the flange has to be.
  The scanner is kept level (cameras side by side) when looking sideways, and
  keeps its roll into the final top-down view so it doesn't spin round.
- **Collision:** all 8 corners of the scanner housing must stay at least
  2 cm above the table, as well as the existing 7 cm rule for the arm.
- **Display:** dark housing, adapter plate, two camera lenses, a projector,
  and a green beam from the lenses to the focus point.

<p align="center">
  <img src="images/python_hemisphere.png" alt="Hemisphere scan with the Polyga scanner" height="230">
  <img src="images/python_square.png" alt="Expanding square scan with the Polyga scanner" height="230">
  <img src="images/python_spiral.png" alt="Spiral scan with the Polyga scanner" height="230">
  <br><em>The same three paths with the Polyga scanner fitted. In the hemisphere scan (left), the blue spheres mark where the lenses are, all aimed at the same point on the object. In the square (centre) and spiral (right), the scanner looks straight down from its working distance, and the green beam shows the focus point.</em>
</p>

### Stage 9 – With vs without the scanner
The scripts were split into two matching sets so the effect of the scanner
can be compared. Both sets share one engine (`inovo_sim.py`), so the tool on
the flange is the only difference.

- A `Tool` class describes the end effector: `bare_flange()` or
  `polyga_scanner()`. It holds the flange-to-TCP offset, the housing corners
  used for collision checks, and the parts that are drawn.
- `report()` prints a summary of every run and appends it to
  `comparison_results.csv`.

| Metric | Meaning |
|---|---|
| `waypoints_reached` / `skipped` / `reach_rate_%` | Waypoints with a valid, collision-free IK solution |
| `ik_time_s`, `ik_attempts` | Planning effort |
| `motion_time_s` | Playback time at a 0.8 rad/s joint speed limit |
| `total_joint_travel_deg` | Sum of all joint movement |
| `max_joint_step_deg` | Largest joint change between neighbouring waypoints |
| `viewpoint_path_length_m` | Distance travelled by the scanner lenses (or the flange, without a scanner) |
| `flange_path_length_m` | Distance travelled by the robot flange |
| `min_arm_gap_to_table_mm` / `min_tool_gap_to_table_mm` | Closest approach to the table |
| `frames_too_close_to_table` | Animation frames that break the clearance rules (should be 0) |

**Results with the default settings** (from `comparison_results.csv`)

| Run | Waypoints reached | Total joint travel | Max joint step | Flange path | Motion time |
|---|---|---|---|---|---|
| Hemisphere – bare flange | 77 / 77 | 2,016° | 39.6° | 2.06 m | 16.8 s |
| Hemisphere – scanner | 77 / 77 | 2,498° | 23.7° | 3.99 m | 19.1 s |
| Square – bare flange | 169 / 169 | 737° | 1.6° | 1.68 m | 10.5 s |
| Square – scanner | 169 / 169 | 720° | 1.6° | 1.68 m | 10.5 s |
| Spiral – bare flange | 300 / 300 | 1,110° | 3.1° | 2.53 m | 17.5 s |
| Spiral – scanner | 300 / 300 | 1,098° | 3.1° | 2.53 m | 17.5 s |

Repeat runs vary by a fraction of a degree, because the IK retries use
random starting guesses.

- **Hemisphere:** fitting the scanner almost doubles the flange path and
  adds about 24% more joint travel, because the wrist has to swing the
  scanner around the object at its working distance.
- **Square and spiral:** the scanner looks straight down, so it only lifts
  the whole arm by a constant height, and the motion is almost the same.
- No run had any frame too close to the table.

### Stage 10 – ROS 2 port
The same planner was ported to a ROS 2 package (`inovo_scan_sim`) that runs
in RViz, including on The Construct. It gives identical results to this
Python version. See the ROS 2 package README for details.

---

## Configuration reference

**`inovo_sim.py`**

| Setting | Default | Meaning |
|---|---|---|
| `TABLE_TOP_Z` | `0.0` | Table surface height (robot base sits on it) |
| `TABLE_SIZE` | `(1.6, 1.2)` | Table length × width |
| `TABLE_CENTRE_XY` | `(0.35, 0.0)` | Table centre relative to the base |
| `CLEARANCE` | `0.07` | Minimum gap between any link and the table |
| `ELBOW_UP` | `True` | Only allow elbow-above-shoulder poses |
| `READY_POSE` | `[0, 0.3, 1.2, 0, 1.0, 0]` rad | Start pose and first IK seed |
| `SCANNER_MODEL` | `"Compact S1"` | Default scanner (each `_scanner` script can choose its own) |
| `MOUNT_PLATE_THICKNESS` | `0.010` | Adapter plate between flange and scanner |
| `SCANNER_CLEARANCE` | `0.02` | Minimum gap between the scanner housing and the table |
| `SHOW_SCAN_BEAM` | `True` | Draw the green beam to the focus point |

**Each movement script:** centre, size, number of points, `BACKEND`
(`"swift"` or `"pyplot"`) and `LOOP`.

---

## Known limitations

- The table is treated as an endless flat surface, so the arm cannot reach
  down past the table edge.
- Neither the arm nor the scanner is checked against the scanned object,
  only against the table.
- The scanner is modelled as mounted in line with the flange. The hand–eye
  calibration transform would give the exact mounting.
- The S1 working distance is 220 mm in one Polyga brochure and 200 mm in
  another. Change `standoff` in `SCANNER_MODELS` if needed.
- Joint angles in the CSV follow the URDF's zero positions. Check these
  against the real controller with one slow move before running a full path
  on hardware.
- The `pyplot` backend shows a stick figure without the table or scanner.

## Possible next steps

- Collision checks between the arm, the scanner and the object.
- Use the hand–eye calibration transform for the scanner mounting.
- Send planned paths to the real robot through `motion_lib`.

## Acknowledgements

- [Robotics Toolbox for Python](https://github.com/petercorke/robotics-toolbox-python) – Peter Corke et al.
- [Swift](https://github.com/jhavl/swift) – browser-based 3D viewer
- [xacrodoc](https://github.com/adamheins/xacrodoc) – URDF/xacro package resolution
