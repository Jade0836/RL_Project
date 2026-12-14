# Cooperative Multi-Robot Radiological Inspection (`rad_check`)

ROS 2 Humble + Gazebo Fortress simulation of a cooperative multi-robot system for autonomous tunnel inspection, air-sample cartridge handover, and radiological clearance scanning.

![LHC Tunnel Simulation Environment](docs/tunnel_overview.png)

## 1. Problem Addressed

In particle accelerator tunnels, mobile inspection robots operating near cooling manifolds must hand over collected samples and pass radiological clearance before entering clean maintenance zones.

This project integrates two heterogeneous robots with a functional dependency:
- **FRA2MO** (differential-drive mobile robot): patrols the tunnel using markerless HSV vision (zero odometry) and reactive 2D LiDAR obstacle avoidance, inspects a cooling manifold leak, docks visually on the yellow `scan_pad`, requests a clearance scan via a ROS 2 Action, and—depending on the manipulator's verdict—either proceeds to the green `clean_zone` or autonomously enters the red `decon_bay` for a HEPA decontamination cycle before returning for a re-scan.
- **KUKA LBR iiwa** (7-DOF manipulator): waits at home, receives the `/rad_check/scan` action goal from FRA2MO, performs eye-in-hand markerless visual alignment to pick the `sample_cartridge` from FRA2MO's rear tray using a `DetachableJoint` gripper, deposits it into a `shielded_cask` with dynamic payload compensation, and executes a 10 s circular Cartesian radiological scan over FRA2MO to decide clearance against a `0.100 uSv/h` threshold.

![KUKA Cartridge Handover](docs/kuka_pick_cartridge.png)

## 2. Simulation Setup

- **Custom Gazebo World** (`rad_check_description/worlds/lhc_tunnel.sdf`): enclosed accelerator tunnel with beamline, cooling manifold and magenta leak marker, corridor lane, static cart obstacle, yellow `scan_pad`, `shielded_cask`, red `decon_bay`, airlock gate, and green `clean_zone`. Physics runs at `250 Hz` (`max_step_size = 0.004 s`).
- **Mobile Robot (`fra2mo_cam.urdf.xacro`)**: FRA2MO base with differential drive plugin, 2D LiDAR (`/lidar`), forward RGB camera (`/fra2mo/camera/image_raw`), and a rear tray holding the dynamic `sample_cartridge` (`0.40 kg`).
- **Manipulator (`iiwa_rad_tool.config.xacro`)**: KUKA LBR iiwa 7-DOF controlled via `ros2_control` `effort_controllers/JointGroupEffortController` at `250 Hz`, equipped with a custom gripper/probe end-effector, downward eye-in-hand camera (`/kuka/scan_camera/image_raw`), and Ignition `DetachableJoint` (`/kuka/magnet/attach`, `/kuka/magnet/detach`, `/kuka/magnet/state`).
- **Manipulator Control (`rad_check_control`)**: KDL operational-space inverse-dynamics torque controller (`KDLController::idCntr`) with damped least-squares Jacobian pseudoinverse, null-space posture regulation, cubic Cartesian trajectory planning, and feedforward gravity compensation (`+0.40 kg`) while carrying the cartridge.

## 3. System Architecture

The workspace consists of three ROS 2 packages:
- `rad_check_interfaces`: defines `action/ScanRequest.action` (goal: `has_sample`, `tray_x`, `tray_y`; result: `cleared`, `peak_dose`, `message`; feedback: `progress`, `phase`, `max_joint_torque`, `radiation_rate`).
- `rad_check_description`: world SDF, cartridge SDF, robot xacros, controller/frame YAML configs, and `sim.launch.py`.
- `rad_check_control`: C++ action server & KDL controller (`kuka_scan_server`), Python vision-based mission FSM (`fra2mo_mission_node.py`), camera HUD overlay (`kuka_cam_hud.py`), `mission_params.yaml`, and top-level configurable `mission.launch.py`.

At runtime, 12 ROS 2 nodes operate concurrently, coordinated by the `/rad_check/scan` action server (`kuka_scan_server`) and client (`fra2mo_mission_node`):

![ROS 2 Computation Graph](docs/rosgraph.png)

## 4. Repository Structure

```text
RL_Project/
├── README.md
├── .gitignore
├── dependencies.repos
├── docker_scripts/
│   ├── Dockerfile
│   ├── docker_build_image.sh
│   ├── docker_run_container.sh
│   └── docker_connect.sh
├── docs/
│   ├── tunnel_overview.png
│   ├── kuka_pick_cartridge.png
│   ├── rosgraph.png
│   ├── fig1_ee_error.png
│   ├── fig2_joint_torque.png
│   ├── fig3_radiation_profile.png
│   └── fig4_hud_overview.png
└── src/
    ├── rad_check_interfaces/
    ├── rad_check_description/
    └── rad_check_control/
```

## 5. Build and Run Instructions

### External Robot Packages
`rad_check_description` depends on the base course packages `ros2_iiwa` (`iiwa_description`) and `ros2_fra2mo`. Clone them into `src/` before building:

```bash
git clone https://github.com/Jade0836/RL_Project.git
cd RL_Project
vcs import src < dependencies.repos
```

Or clone manually:
```bash
git clone https://github.com/RoboticsLab2026/ros2_iiwa.git src/ros2_iiwa
git clone https://github.com/RoboticsLab2026/ros2_fra2mo.git src/ros2_fra2mo
```

### Option A: Docker (Recommended)

1. Build the Docker image (ROS 2 Humble, Gazebo Fortress, `ros2_control`, KDL, OpenCV):
   ```bash
   cd docker_scripts
   ./docker_build_image.sh
   ```
2. Start the container with X11 GUI forwarding and mounted workspace:
   ```bash
   ./docker_run_container.sh
   ```
3. *(Optional)* Open a second shell inside the running container:
   ```bash
   ./docker_connect.sh
   ```

### Option B: Native ROS 2 Humble + Gazebo Fortress

Ensure ROS 2 Humble, Gazebo Fortress (`ros-humble-ros-gz`, `ros-humble-ign-ros2-control`), `ros2_control`, `liborocos-kdl-dev`, `ros-humble-kdl-parser`, `ros-humble-cv-bridge`, and `python3-opencv` are installed, then build:

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
export IGN_GAZEBO_RESOURCE_PATH="$(pwd)/install/rad_check_description/share/rad_check_description/models:$(pwd)/install/ros2_fra2mo/share/ros2_fra2mo/models:$(pwd)/install/iiwa_description/share:${IGN_GAZEBO_RESOURCE_PATH}"
export GZ_SIM_RESOURCE_PATH="${IGN_GAZEBO_RESOURCE_PATH}:${GZ_SIM_RESOURCE_PATH}"
```

### Running the Simulation

Launch the complete autonomous mission with one configurable launch file:

- **Clean scenario** (`hotspot_active:=false`, default — FRA2MO cleared on first scan and enters `clean_zone`):
  ```bash
  ros2 launch rad_check_control mission.launch.py
  ```
- **Contaminated hotspot scenario** (`hotspot_active:=true` — 1st scan detects hotspot, triggers autonomous HEPA decontamination in `decon_bay`, visual re-docking on `scan_pad`, post-decon re-scan, and final entry into `clean_zone`):
  ```bash
  ros2 launch rad_check_control mission.launch.py hotspot_active:=true
  ```

#### Configurable Launch Arguments (`mission.launch.py`)

| Argument | Default | Description |
|---|---|---|
| `hotspot_active` | `false` | Enables simulated radiological hotspot on FRA2MO (`true` / `false`) |
| `fra2mo_x` | `-5.6` | Initial X coordinate of FRA2MO in the tunnel |
| `fra2mo_y` | `0.0` | Initial Y coordinate of FRA2MO in the tunnel |
| `max_retries` | `1` | Maximum decontamination + re-scan cycles before quarantine |
| `launch_hud` | `true` | Launches `kuka_cam_hud.py` publishing `/kuka/scan_camera/debug_image` |
| `mission_delay` | `15.0` | Startup delay (s) before launching `fra2mo_mission_node` |
| `params_file` | `config/mission_params.yaml` | ROS 2 parameter YAML for mission and HUD nodes |

To inspect the live camera overlays in a second terminal:
```bash
ros2 run rqt_image_view rqt_image_view /fra2mo/camera/debug_image
ros2 run rqt_image_view rqt_image_view /kuka/scan_camera/debug_image
```

## 6. Expected Simulation Results

Both scenarios complete autonomously without collisions or torque saturation:

| Metric | Clean Run (`hotspot_active:=false`) | Hotspot Run (`hotspot_active:=true`) |
|---|---|---|
| Eye-in-hand pick alignment residual | `0.1 mm` (1 iteration) | `0.2 mm` (1 iteration) |
| Circular scan EE tracking error | Mean `0.47 mm`, max `1.03 mm` | Mean `0.47 mm`, max `1.03 mm` |
| Peak joint torque (`max_i \|tau_i\|`) | `43.0 Nm` (J2, 26.9% of `160 Nm` limit) | `43.0 Nm` (J2, zero saturation) |
| 1st scan peak dose (`threshold = 0.100 uSv/h`) | `0.035 uSv/h` (**CLEARED**) | `0.568 uSv/h` (**CONTAMINATED** -> decon) |
| Post-decon re-scan peak dose | — | `0.046 uSv/h` (**CLEARED**) |
| Final outcome | Docked in `clean_zone` | Decon + re-scan -> docked in `clean_zone` |

### Cartesian End-Effector Tracking Error
![KUKA EE Tracking Error](docs/fig1_ee_error.png)

### Joint Torque Envelope
![KUKA Joint Torque Envelope](docs/fig2_joint_torque.png)

### Radiological Survey Profile (Clean vs Hotspot vs Post-Decon Re-scan)
![Radiological Survey Profile](docs/fig3_radiation_profile.png)

### Markerless Vision & Radiological HUD Debug Output
![Vision and HUD Overview](docs/fig4_hud_overview.png)
