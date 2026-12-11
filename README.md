# Unitree MuJoCo Simulator

A comprehensive Python-based simulation framework for Unitree robots using MuJoCo physics engine and the [unitree_sdk2_python](https://github.com/unitreerobotics/unitree_sdk2_python).

## Overview

This project provides a bridge between Unitree robots and MuJoCo physics simulator, allowing you to:
- Simulate Unitree quadruped and humanoid robots in a physics-accurate environment
- Control simulated robots using the Unitree SDK2 interface (same API as real robots)
- Support multiple visualization backends (MuJoCo Viewer, MuJoCo Studio, mjswan)
- Interact with robots via keyboard, joystick, or programmatic control
- Test control algorithms and behaviors before deploying to real hardware

## Requirements

- Python 3.11+
- MuJoCo physics engine
- [unitree_sdk2_python](https://github.com/unitreerobotics/unitree_sdk2_python)
- PyYAML for configuration
- PyGame for joystick support (optional)
- NumPy for numerical operations

## Installation

### 1. Create Python Env and Install Dependencies

```bash
conda create -n unitree_mujoco python=3.12
conda activate unitree_mujoco

pip install -r requirements.txt
```

### 2. Install Unitree SDK2 Python

Tutorial: [https://support.unitree.com/home/en/developer/Python](https://support.unitree.com/home/en/developer/Python)

### 3. Configure Your Environment

Create or modify `config.yaml` with your desired settings.

## Usage

### Quick Start with MuJoCo Viewer

```bash
python unitree_mujoco.py
```

This will launch the default MuJoCo viewer with the configured robot.

### Using MuJoCo Studio (Web-Based)

```bash
python unitree_mujoco.py --simulator mujoco-studio
```

The simulator will open in your default web browser with an interactive 3D view.

## Features

### 1. DDS Bridge to Unitree SDK2

The `UnitreeSdk2Bridge` class provides bidirectional communication with Unitree SDK2:
- Publishes low-level robot state (joint positions, velocities, IMU data)
- Receives low-level commands (joint torques, positions, velocities)
- Publishes high-level sport mode state
- Receives wireless controller inputs

### 2. Joystick Support

Control the robot with a gamepad/joystick:
```bash
python unitree_mujoco.py --use_joystick true --joystick_type xbox  # or switch
```

### 3. Elastic Band Simulation

Apply virtual spring forces to the robot (useful for humanoid balance testing):
```bash
python unitree_mujoco.py --enable_elastic_band true
```

### 4. LiDAR Simulation

Simulate LiDAR sensors and publish point clouds over DDS:
```bash
python unitree_mujoco.py --lidar l2
```

See [LiDAR Simulation](#lidar-simulation) for details.

## Project Structure

```
unitree_mujoco/
├── README.md                           # This file
├── requirements.txt                    # Python dependencies
├── config.yaml                         # Configuration file
├── lidar_config.yaml                   # LiDAR sensor configuration
├── unitree_mujoco.py                   # Main MuJoCo simulator class
├── unitree_mjswan.py                   # mjswan simulator class
├── unitree_lidar.py                    # LiDAR simulation and PointCloud2 publishing
├── unitree_sdk2py_bridge.py            # Unitree SDK2 bridge implementation
├── unitree_robots/                     # Robot model definitions
│   ├── g1/                             # G1 humanoid robot
│   ├── go2/                            # GO2 quadruped robot
│   └── ...
└── terrain_tool/                       # Terrain generation utilities
```

## Architecture

### UnitreeMujoco Class

Main simulator class that:
- Loads robot XML models from `unitree_robots/` directory
- Initializes MuJoCo physics simulation
- Manages viewer/rendering backend
- Runs simulation loop in separate thread
- Bridges DDS communication with Unitree SDK2

```python
from unitree_mujoco import UnitreeMujoco

config = {
    'robot': 'g1',
    'robot_scene': 'scene.xml',
    # ... other config
}

simulator = UnitreeMujoco(config)
simulator.SimulationThread()
```

### UnitreeSdk2Bridge Class

Handles all communication between simulation and Unitree SDK2:
- Subscribes to low-level commands from real robot controllers
- Publishes simulated robot state to match real robot API
- Supports both quadruped (GO, B2, A2, AS2, R1) and humanoid (G1, H1, H2) robots

## Communication Protocol

The simulator uses DDS (Data Distribution Service) through Unitree SDK2 for communication:

**Published Topics:**
- `rt/lowstate` - Low-level robot state (joints, velocities, forces)
- `rt/sportmodestate` - High-level sport mode state
- `rt/wirelesscontroller` - Wireless controller input
- `rt/utlidar/cloud*` - LiDAR point clouds (`sensor_msgs/msg/PointCloud2`), see `lidar_config.yaml`

**Subscribed Topics:**
- `rt/lowcmd` - Low-level robot commands
- `rt/mujoco_cmd` - MuJoCo-specific commands

## Configuration Details

### Simulator Types

- **mujoco** - Native MuJoCo viewer (fastest, local rendering)
- **mujoco-studio** - Web-based interface (accessible remotely, feature-rich)
- **mjswan** - Alternative mjswan framework

### Domain ID and Interface

- `domain_id`: DDS domain for communication (use 1 for local testing)
- `interface`: Network interface for DDS communication
  - Use `"lo"` for localhost (local testing)
  - Use ethernet interface name (e.g., `"eth0"`) for real robot communication

### Timing Parameters

- `simulate_dt`: Physics simulation timestep (default 0.005s = 200Hz)
- `viewer_dt`: Viewer refresh rate (default 0.02s = 50Hz)

For stable simulation, `simulate_dt` should be smaller than the time required to render one frame.

## LiDAR Simulation

The simulator emulates LiDAR sensors by ray casting against the MuJoCo scene (powered by [`mujoco_lidar`](https://github.com/mactavish10/mujoco-lidar)) and publishes the resulting point cloud as a `sensor_msgs/msg/PointCloud2` message over DDS.

### Quick Start

```bash
# Livox MID-360 style LiDAR
python unitree_mujoco.py --lidar mid360

# Unitree L2 style LiDAR (96 channels x 900 horizontal rays)
python unitree_mujoco.py --lidar l2

# Same as l2, with motion distortion correction (published in odom frame)
python unitree_mujoco.py --lidar l2_deskewed
```

The LiDAR is mounted on a `site` defined in the robot MJCF (e.g. `lidar`, `mid360_link`). If a scene mounts the robot as a sub-model with a `prefix`, the site name is resolved automatically.

### Configuration

LiDAR profiles live in `lidar_config.yaml`:

| Key | Description |
| --- | --- |
| `topic_points` | DDS topic for the point cloud (`sensor_msgs/msg/PointCloud2`) |
| `topic_imu` | DDS topic for IMU data (`sensor_msgs/msg/Imu`, reserved) |
| `frame_id` | `header.frame_id` of the published point cloud |
| `lidar_site` | MuJoCo `site` name the LiDAR is mounted on |
| `cutoff_dist` | Maximum detection range in meters |
| `points_frequency` | Point cloud publishing rate in Hz |
| `deskew` | Enable per-ray motion distortion correction |

### LiDAR Types

- **`mid360`** - Livox MID-360 style scanning pattern.
- **`l2`** - Unitree L2 style pattern: 96 vertical channels with elevation 0°-89.5°, 900 horizontal azimuths spanning 360°.
- **`l2_deskewed`** - Same ray pattern as `l2`, but each ray is assigned a timestamp within the scan period and transformed using the interpolated LiDAR pose (scan start/end), removing motion distortion. The corrected cloud is published in the `odom` (world) frame.

> **Note**: ray casting uses `backend="cpu"` by default (alternatives: `taichi`, `jax`, `warp`). The LiDAR site's own body is excluded from ray hits so the beam does not immediately strike the robot.

## Terrain Tool

Included terrain generation utilities for creating complex environments:

```bash
# See terrain_tool/readme.md or readme_zh.md for details
```

## References

- [MuJoCo Documentation](https://mujoco.readthedocs.io/)
- [Unitree SDK2 Python](https://github.com/unitreerobotics/unitree_sdk2_python)
- [Unitree Robotics](https://www.unitree.com//)
