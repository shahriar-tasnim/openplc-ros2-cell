# OpenPLC–ROS 2 Robotic Sorting Cell

[![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/jazzy/)
[![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-F58113)](https://gazebosim.org/docs/harmonic/)
[![OpenPLC](https://img.shields.io/badge/OpenPLC-Runtime%20v4-0078D4)](https://github.com/Autonomy-Logic/openplc-runtime)
![Protocol](https://img.shields.io/badge/Protocol-Modbus%20TCP-16877A)
![Platform](https://img.shields.io/badge/Ubuntu-24.04-E95420?logo=ubuntu&logoColor=white)
![Status](https://img.shields.io/badge/Status-Research%20prototype-blue)

An industrial automation and robotics research project integrating **OpenPLC, ROS 2 Jazzy, Gazebo Harmonic, a UR5e manipulator, and ArUco-based machine vision** into a simulated parcel sorting cell.

The project investigates PLC-based virtual commissioning, industrial communication, robotic motion control, perception, and the effect of control-system timing on production throughput — before deploying to physical hardware.

> **PLC decides. ROS 2 executes. Computer vision identifies. Gazebo simulates the plant.**

<p align="center">
  <img src="camera_pick.png" alt="Gazebo overhead camera view of ArUco-labeled parcels at the picking station" width="560">
  <br><em>Actual simulated camera view of the parcel picking station.</em>
</p>

## Project highlights

- IEC 61131-3 Structured Text (ST) PLC sequencing with permissives, fault states, timers and robot handshaking.
- Bidirectional Modbus TCP integration between OpenPLC and ROS 2.
- UR5e motion using precomputed inverse-kinematics poses and `ros2_control` joint trajectories.
- Automated feeding, conveyor transport, vision-guided routing, simulated grasping and placement.
- Thirty-six uniquely labeled parcels routed to three pallets and a reject station.
- TF-based parcel attachment and placement synchronized with robot motion.
- ROS 2 bag recording and Python-based extraction of parcel-level performance metrics.

## System architecture

```mermaid
flowchart LR
    PLC["OpenPLC Runtime v4<br/>Structured Text state machine"] <-->|"Modbus TCP :1502"| MB["Modbus bridge"]
    MB -->|ConveyorRun| CONV[Conveyor node]
    MB -->|RobotStart / RobotReset| ROB[UR5e robot node]
    FEED[Parcel feeder] --> CONV
    CONV -->|PartAtPick| MB
    CONV -->|PartAtPick| SORT[Sorter]
    FEED -->|Active parcel ID| SORT
    GZ["Gazebo Harmonic<br/>UR5e + camera + parcels"] -->|Camera via ros_gz_bridge| VISION[ArUco detector]
    VISION -->|Detected label| SORT
    SORT -->|Current sort decision| ROB
    SORT -->|Current sort decision| GRASP[Grasp manager]
    ROB -->|Busy / Done / Home / Fault| MB
    ROB -->|Robot status| GRASP
    ROB -->|Joint trajectories via ros2_control| GZ
    GRASP -->|TF-based parcel pose updates| GZ
    CONV -->|Parcel pose updates| GZ
    ROB -->|Busy / Done| FEED
```

### Technology stack

| Layer | Technology |
| --- | --- |
| PLC logic | OpenPLC Runtime v4, IEC 61131-3 Structured Text |
| Industrial network | Modbus TCP, pymodbus |
| Robotics middleware | ROS 2 Jazzy, Python, rclpy |
| Simulation | Gazebo Harmonic, ros_gz_bridge |
| Robot | Universal Robots UR5e, ros2_control, TF2 |
| Perception | OpenCV ArUco, overhead camera |
| Instrumentation | rosbag2 (MCAP), CSV, JSON |
| Development platform | Ubuntu 24.04 LTS |

## Sorting operation

1. The feeder selects one of 36 parcels in randomized order.
2. The PLC starts the conveyor; the parcel travels to the pick station.
3. `PartAtPick` stops the conveyor and enables classification. Vision and the PLC handshake proceed in parallel.
4. The detector selects the marker closest to the calibrated pick point. The sorter normally requires two consistent detections.
5. The robot waits for both `RobotStart` and a fresh sort decision, then performs `PICK → LIFT → PLACE → PRE_PICK`.
6. The grasp manager follows the robot tool pose and releases the parcel at its destination.
7. `RobotBusy` / `RobotDone` feedback completes the PLC cycle and allows the next parcel to be fed.

### Sorting classes

| Destination | ArUco IDs | Parcels |
| --- | --- | ---: |
| Pallet A | 0–11, excluding reject IDs | 10 |
| Pallet B | 12–23, excluding reject IDs | 10 |
| Pallet C | 24–35, excluding reject IDs | 10 |
| Reject | 3, 9, 17, 22, 28, 34 | 6 |

All 36 parcels have identical orange bodies and unique labels. Reject classification is ID-based, not physical defect inspection. The current repository uses the feeder's known ID to gate vision detections and as a fallback after a one-second timeout. Camera-only routing was evaluated in the later research configuration.

## Research results

The submitted manuscript, *Clock-Aware Characterization of Timing, Control Integration, and Throughput Limits in a Simulated ROS 2–OpenPLC Robotic Sorting Cell*, reports a controlled study covering **26 conditions, 52 runs, and 1,872 parcel cycles**.

| Metric | Result reported in the manuscript |
| --- | ---: |
| Correct camera-only routing | 558/560 (99.6%) |
| Correct routing with ID gating | 1,260/1,260 (100%) |
| Projected cycle time, speed scale 0.4 → 1.0 | 7.27 → 5.13 s (29.4% reduction) |
| Projected cycle time after timing optimization | 3.90 s |
| Projected throughput, reference → optimized | 11.7 → 15.4 parcels/min (~32% increase) |
| PLC + Modbus integration overhead vs. ROS-only baseline | 0.38 s/parcel |
| Clock-aware projection across tested simulator speeds | 5.09–5.13 s (<1% spread) |

The optimized configuration shortened the done-signal hold from 1.0 to 0.2 s and the minimum motion segment time from 0.45 to 0.20 s. The corresponding measured wall-clock cycle time was 5.64 s; 3.90 s is the projection to real-time operation, not a physical robot measurement.

**Key finding:** Increasing robot speed alone does not maximize throughput. PLC polling, handshakes, conveyor transport, fixed signal holds and simulation-clock effects all influence system-level performance.

> [!NOTE]
> These results are from the submitted research manuscript, not a new benchmark of this GitHub checkout. The visible repository contains earlier experiment recordings and extractors; the full 26-condition campaign, ROS-only sequencer and newer clock-aware analysis tools described in the manuscript are not all present in this branch. Physical-hardware validation remains future work.

## Repository structure

```text
openplc-ros2-cell/
├── openplc/
│   ├── openplc_ros2_pick_place.st    # Main PLC cell program
│   └── main.st                     # Simple PLC blink test
├── src/
│   ├── pick_place_cell_controller/
│   │   └── pick_place_cell_controller/
│   │       ├── modbus_bridge_node.py
│   │       ├── gazebo_robot_node.py
│   │       ├── conveyor_node.py
│   │       ├── grasp_manager.py
│   │       ├── part_spawner.py
│   │       ├── label_detector.py
│   │       ├── sorter.py
│   │       ├── station_poses.py
│   │       └── sort_destinations.py
│   └── pick_place_cell_gazebo/
│       ├── launch/
│       │   ├── cell_bringup.launch.py
│       │   └── cell_sim.launch.py
│       ├── config/
│       ├── urdf/
│       ├── models/
│       └── worlds/
├── experiments/analysis/
│   ├── extract_metrics.py
│   └── extract_metrics_v2.py
├── experiment_data/
├── camera_pick.png
├── SORTING_FIXES.md
├── STATUS.md
└── README.md
```

## Getting started

### 1. Prerequisites

Install Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic and OpenPLC Editor / Runtime v4. See the [ROS 2 installation guide](https://docs.ros.org/en/jazzy/Installation.html) and [OpenPLC Runtime repository](https://github.com/Autonomy-Logic/openplc-runtime).

With ROS 2 Jazzy installed and its apt repository configured:

```bash
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install -y python3-colcon-common-extensions python3-rosdep \
  python3-numpy python3-opencv python3-pymodbus \
  ros-jazzy-ros-gz ros-jazzy-gz-ros2-control \
  ros-jazzy-ros2-controllers ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher ros-jazzy-rosbag2-storage-mcap \
  ros-jazzy-ur-description ros-jazzy-ur-simulation-gz
```

If a UR package is unavailable for your installation, install the Jazzy-compatible packages from [Universal Robots ROS 2 Description](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description) and [Universal Robots ROS 2 Gazebo Simulation](https://github.com/UniversalRobots/Universal_Robots_ROS2_GZ_Simulation), and source the workspace containing them before building this project.

Verify that the Python environment used by ROS 2 provides the APIs used by the checked-in nodes:

```bash
python3 -c 'import cv2; print(cv2.__version__); assert hasattr(cv2.aruco, "ArucoDetector")'
python3 -c 'from pymodbus.datastore import ModbusSlaveContext; import pymodbus; print(pymodbus.__version__)'
```

The bridge uses the older `ModbusSlaveContext` / `zero_mode` API, and the detector requires `cv2.aruco.ArucoDetector`. If the checks fail, one option is to install compatible Python wheels into a dedicated local directory, without modifying the system Python installation:

```bash
sudo apt install -y python3-pip
python3 -m pip install --target "$HOME/.local/openplc-cell-python" --no-deps \
  pymodbus==3.6.9 opencv-contrib-python==4.10.0.84
export PYTHONPATH="$HOME/.local/openplc-cell-python${PYTHONPATH:+:$PYTHONPATH}"
```

The example pins are compatibility suggestions, not a tested lockfile. Re-run the import checks after installation. If using this workaround, export the same `PYTHONPATH` in the terminal where you launch the cell. Avoid globally installing packages with `sudo pip`.

### 2. Clone and build

```bash
git clone https://github.com/shahriar-tasnim/openplc-ros2-cell.git
cd openplc-ros2-cell
source /opt/ros/jazzy/setup.bash
# Run sudo rosdep init once if rosdep has not been initialized.
rosdep update
rosdep install --from-paths src --ignore-src -r -y --rosdistro jazzy
```

**Important portability fix:** The checked-in world contains absolute ArUco texture paths from the original development machine. Before building, update those paths to match your checkout. This changes only your local world file.

```bash
python3 - <<'PY'
from pathlib import Path
root = Path.cwd().resolve()
world = root / 'src/pick_place_cell_gazebo/worlds/cell_world.sdf'
old = '/home/cxt13/openplc_ros2_cell_ws/src/'
world.write_text(world.read_text().replace(old, str(root / 'src') + '/'))
PY

colcon build --symlink-install
source install/setup.bash
```

### 3. Launch the simulated cell

```bash
ros2 launch pick_place_cell_gazebo cell_bringup.launch.py
```

The bringup launches Gazebo, the robot and controllers, then starts the Modbus bridge, robot node, conveyor, grasp manager, detector, sorter and a single feeder in a staggered sequence. Its default robot speed scale is 0.60.

To launch at full speed:

```bash
ros2 launch pick_place_cell_gazebo cell_bringup.launch.py robot_speed_scale:=1.0
```

To inspect the simulation without launching the entire control stack, use `ros2 launch pick_place_cell_gazebo cell_sim.launch.py` instead. Do not launch both files simultaneously.

### 4. Configure OpenPLC

Start the OpenPLC Runtime **after** the Modbus bridge is listening. In OpenPLC Editor, create or open a project containing [`openplc/openplc_ros2_pick_place.st`](openplc/openplc_ros2_pick_place.st), assign that program to the PLC task, configure the Modbus I/O mapping below, then connect, transfer and start the program. `main.st` is only a blink test, not the sorting controller.

| Setting | Value |
| --- | --- |
| PLC role | Modbus TCP client |
| ROS 2 bridge role | Modbus TCP server |
| Server address (same host) | `127.0.0.1` |
| TCP port | `1502` |
| Output coils | Offset 0, count 8 |
| Input discrete bits | Offset 0, count 12 |
| Bridge exchange interval | 100 ms (hardcoded in this checkout) |

Match the OpenPLC remote I/O groups and local IEC addresses to the bridge. UI field names vary by OpenPLC version. Keep the bridge on a trusted, isolated simulation network: the checked-in server binds to `0.0.0.0` and Modbus TCP does not provide authentication or encryption.

<details>
<summary>Complete PLC I/O mapping</summary>

| Coil offset | IEC address | PLC tag | ROS 2 topic |
| ---: | --- | --- | --- |
| 0 | `%QX0.0` | ConveyorRun | `/cell/conveyor_run` |
| 1 | `%QX0.1` | RobotStart | `/cell/robot_start` |
| 2 | `%QX0.2` | RobotReset | `/cell/robot_reset` |
| 3 | `%QX0.3` | MoveHome | `/cell/move_home` |
| 4–7 | `%QX0.4–0.7` | CycleActive, GreenLamp, FaultLamp, PLCHeartbeat | PLC status bits; not bridged |

| Input offset | IEC address | PLC tag | ROS 2 topic/source |
| ---: | --- | --- | --- |
| 0 | `%IX0.0` | StartPB | `/cell/start_pb` |
| 1 | `%IX0.1` | StopPB | `/cell/stop_pb` |
| 2 | `%IX0.2` | ResetPB | `/cell/reset_pb` |
| 3 | `%IX0.3` | AutoMode | `/cell/auto_mode` |
| 4 | `%IX0.4` | SafetyOK | `/cell/safety_ok` |
| 5 | `%IX0.5` | PartAtPick | `/cell/part_at_pick` |
| 6 | `%IX0.6` | PlaceAreaClear | `/cell/place_area_clear` |
| 7 | `%IX0.7` | CommunicationOK | Bridge sets true during exchange |
| 8 | `%IX1.0` | RobotHome | `/cell/robot_home` |
| 9 | `%IX1.1` | RobotBusy | `/cell/robot_busy` |
| 10 | `%IX1.2` | RobotDone | `/cell/robot_done` |
| 11 | `%IX1.3` | RobotFault | `/cell/robot_fault` |

</details>

### 5. Start and stop automatic operation

From a second terminal, in the workspace:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash

# Hold each simulated pushbutton long enough for the PLC to sample it.
ros2 topic pub --once /cell/reset_pb std_msgs/msg/Bool '{data: true}'
sleep 0.5
ros2 topic pub --once /cell/reset_pb std_msgs/msg/Bool '{data: false}'
ros2 topic pub --once /cell/start_pb std_msgs/msg/Bool '{data: true}'
sleep 0.5
ros2 topic pub --once /cell/start_pb std_msgs/msg/Bool '{data: false}'
```

The bridge initializes AutoMode, SafetyOK and PlaceAreaClear to true for simulation. These are **not** hardware safety signals. Check the robot is home and no fault is active before starting.

To request a stop:

```bash
ros2 topic pub --once /cell/stop_pb std_msgs/msg/Bool '{data: true}'
sleep 0.5
ros2 topic pub --once /cell/stop_pb std_msgs/msg/Bool '{data: false}'
```

This requests a PLC stop; it is not a safety-rated emergency stop and does not guarantee cancellation of a trajectory already in progress.

## Experimentation and data analysis

### Robot speed and motion timing

With the full cell running, read or change the speed parameter before starting a new experimental run:

```bash
ros2 param get /gazebo_robot speed_scale
ros2 param set /gazebo_robot speed_scale 0.4
ros2 param set /gazebo_robot min_move_time 0.45
ros2 param get /gazebo_robot trajectory_margin
```

Use separate, consistently labeled runs for each speed scale (e.g. 0.4, 0.6, 0.8, 1.0). Restart the cell to reset the feeder between runs. The 1.0 s done hold and 0.1 s bridge exchange are fixed in the checked-in implementation; the newer manuscript configurations should not be treated as launch arguments for this version.

### Record an experiment

Start recording before the PLC start command, then stop the recorder with `Ctrl+C` after the 36-parcel run finishes. Use a fresh output name for each trial.

```bash
mkdir -p experiment_data
ros2 bag record -s mcap -o experiment_data/robot040_r04 \
  /clock /cell/active_part /cell/conveyor_run /cell/part_at_pick \
  /cell/detected_label /cell/destination /cell/sort_decision \
  /cell/robot_start /cell/robot_busy /cell/robot_done \
  /cell/robot_fault /cell/robot_status /cell/modbus_bridge_status
```

### Extract metrics

```bash
python3 experiments/analysis/extract_metrics_v2.py \
  experiment_data/robot040_r04 --expected-parcels 36
```

The extractor generates `parcels_v2.csv` and `run_summary_v2.json` in the bag directory. It reports cycle completion, commanded routing accuracy, vision confirmation, timing intervals, and raw-window throughput. It does **not** implement the full clock-aware projection in the submitted paper.

For reliable performance studies, distinguish wall-clock time from Gazebo simulation time, record `/clock`, and report the achieved real-time factor. Do not interpret wall-clock throughput as a physical system's validated throughput.

## Engineering challenges and troubleshooting

| Challenge | Solution or diagnostic |
| --- | --- |
| RobotStart did not reach the arm | Trace the PLC output through coil 1 and `/cell/robot_start`; use explicit IEC I/O addressing and start the bridge before the PLC. |
| Duplicate feeder nodes | Launch only one feeder using `cell_bringup.launch.py`. |
| Wrong marker selected when multiple labels were visible | Select the nearest marker and require consistent detections. Camera-only distractor rejection remains future work. |
| Stale sorting destination / race condition | Wait for a fresh `/cell/sort_decision` before motion; consume the decision after completion. |
| Parcel appeared to lead or lag the gripper | Follow the actual tool TF rather than a separate timed motion script. |
| No ArUco labels on a new machine | Fix absolute texture paths in `cell_world.sdf` and check camera image delivery. |
| Inconsistent cycle-time measurements | Separate wall-clock and simulation-clock phases in the research methodology. |

Useful diagnostics:

```bash
ros2 node list
ros2 control list_controllers
ros2 topic echo /cell/modbus_bridge_status
ros2 topic echo /cell/robot_start
ros2 topic echo /cell/sort_decision
ros2 topic echo /cell/robot_status
ros2 topic hz /cell/camera/image
ros2 run tf2_ros tf2_echo base_link tool0
ss -ltn | grep ':1502'
```

See [SORTING_FIXES.md](SORTING_FIXES.md) for the synchronization changes and [STATUS.md](STATUS.md) for the historical integration debugging notes. The latter describes an earlier development state, not a current test report.

## Roadmap

- [x] Integrate OpenPLC with ROS 2 using Modbus TCP.
- [x] Implement automated UR5e parcel sorting with ArUco vision.
- [x] Resolve key feeder, vision and robot synchronization issues.
- [x] Conduct simulation-based performance experiments and submit the research manuscript.
- [ ] Publish and document the complete research experiment tooling and reproducibility instructions.
- [ ] Replace fixed done-signal holds with an explicit acknowledgment handshake.
- [ ] Improve camera-only routing robustness against distractor markers.
- [ ] Investigate overlapping conveyor transport and robot motion.
- [ ] Validate timing and control behavior with a physical PLC and UR5e.
- [ ] Explore HMI/SCADA and AI-assisted supervisory control.

## Research and citation

This project was developed as part of research at Lamar University, Beaumont, Texas, USA.

**Manuscript (submitted to the Journal of Robotics):**

Shahriar Tasnim, Hassan Zargarzadeh, and Md Majharul Islam. *Clock-Aware Characterization of Timing, Control Integration, and Throughput Limits in a Simulated ROS 2–OpenPLC Robotic Sorting Cell.* Submitted manuscript, 2026.

Please cite the repository or manuscript when building upon this work. Publication details and a DOI can be added once available. For questions, feedback or collaboration, open a [GitHub issue](https://github.com/shahriar-tasnim/openplc-ros2-cell/issues).

## License and limitations

The ROS package manifests identify Apache-2.0, while the submitted manuscript describes the research software as MIT-licensed. A repository-wide license was not found in the inspected branch. Consult the individual package license notices and confirm repository-wide licensing with the maintainers before redistribution.

This is a research simulation, not a production-ready or safety-certified control system. Grasping is modeled through logical pose attachment; physical grasp dynamics, safety validation and real-hardware timing are outside the current simulation results. The bridge's simulated CommunicationOK signal is not an independent network watchdog.

## Acknowledgments

Built using OpenPLC, ROS 2, Gazebo, Universal Robots' ROS 2 descriptions and simulation packages, OpenCV and the wider open-source robotics community.
