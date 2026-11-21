# Unitree MuJoCo Simulator

A comprehensive Python-based simulation framework for Unitree robots using MuJoCo physics engine and the [unitree_sdk2_python](https://github.com/unitreerobotics/unitree_sdk2_python).

## Overview

This project provides a bridge between Unitree robots and MuJoCo physics simulator, allowing you to:
- Simulate Unitree quadruped and humanoid robots in a physics-accurate environment
- Control simulated robots using the Unitree SDK2 interface (same API as real robots)
- Support multiple visualization backends (MuJoCo Viewer, MuJoCo Studio, mjswan)
- Interact with robots via keyboard, joystick, or programmatic control
- Test control algorithms and behaviors before deploying to real hardware

## Supported Robots

The simulator supports the following Unitree robot models:

**Quadrupeds:**
- GO2 / GO2W (Wheeled variant)
- B2 / B2W (Wheeled variant)
- A2
- AS2
- R1

**Humanoids:**
- G1
- H1 / H1_2
- H2

## Requirements

- Python 3.11+
- MuJoCo physics engine
- Unitree SDK2 for Python
- PyYAML for configuration
- PyGame for joystick support (optional)
- NumPy for numerical operations

## Installation

### 1. Install Dependencies

```bash
pip install -r requirements.txt
```

Required packages:
- `mujoco` - Physics simulation engine
- `mujoco-studio` - Web-based visualization (optional)
- `pyyaml` - Configuration file parsing
- `pygame` - Joystick input support
- `numpy` - Numerical computations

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
```python
# In config.yaml:
use_joystick: 1
joystick_type: "xbox"  # or "switch"
```

### 3. Keyboard Control (Not Available)

Enable keyboard input for robot control:
```python
# In config.yaml:
use_keyboard: 1
```

### 4. Elastic Band Simulation

Apply virtual spring forces to the robot (useful for humanoid balance testing):
```python
# In config.yaml:
enable_elastic_band: 1
```

## Project Structure

```
unitree_mujoco/
├── README.md                           # This file
├── requirements.txt                    # Python dependencies
├── config.yaml                         # Configuration file
├── unitree_mujoco.py                   # Main MuJoCo simulator class
├── unitree_mjswan.py                   # mjswan simulator class
├── unitree_sdk2py_bridge.py            # Unitree SDK2 bridge implementation
├── unitree_robots/                     # Robot model definitions
│   ├── g1/                            # G1 humanoid robot
│   ├── go2/                           # GO2 quadruped robot
│   └── ...
├── terrain_tool/                       # Terrain generation utilities
└── dist/                              # Distribution/build artifacts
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
    'robot_type': 'humanoid',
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
- `rt/mujoco_cmd` - MuJoCo-specific commands

**Subscribed Topics:**
- `rt/lowcmd` - Low-level robot commands
- `rt/wirelesscontroller` - Wireless controller input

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

## Examples

### Basic Simulation

```python
import yaml
from unitree_mujoco import UnitreeMujoco

# Load configuration
with open("config.yaml", "r") as f:
    config = yaml.safe_load(f)

# Create simulator
simulator = UnitreeMujoco(config)

# Run simulation in background thread
import threading
sim_thread = threading.Thread(target=simulator.SimulationThread)
sim_thread.start()

# Keep main thread alive
sim_thread.join()
```

### With Joystick Control

```yaml
# config.yaml
use_joystick: 1
joystick_type: "xbox"
joystick_device: 0
```

Then run: `python unitree_mujoco.py`

## Terrain Tool

Included terrain generation utilities for creating complex environments:

```bash
# See terrain_tool/readme.md or readme_zh.md for details
```

## Troubleshooting

### "Cannot connect to robot via DDS"
- Ensure the correct `domain_id` matches your network setup
- Check `interface` setting matches your network configuration
- For localhost testing, use `interface: "lo"` and `domain_id: 1`

### "Module not found: unitree_sdk2py"
- Install Unitree SDK2: `pip install unitree-sdk2py`

### Low simulation performance
- Increase `simulate_dt` to reduce update frequency
- Use native `mujoco` viewer instead of `mujoco-studio`
- Reduce viewer refresh rate by increasing `viewer_dt`

### Joystick not detected
- Ensure joystick is connected and recognized by OS
- Try different `joystick_device` number (0, 1, 2, ...)
- Check device list with `pygame.joystick.get_count()`

## Robot Information

For specific joint indices and sensor information, see:
- `unitree_robots/g1/g1_joint_index_dds.md` - G1 joint/sensor mapping

Each robot directory contains:
- `scene.xml` - Main scene file
- `model.xml` - Robot model definition
- Additional XML files for specific configurations

## Contributing

To add support for new robots:

1. Add robot model XML files to `unitree_robots/<robot_name>/`
2. Update configuration options in `config.yaml` documentation
3. Test with both simulator backends

## References

- [MuJoCo Documentation](https://mujoco.readthedocs.io/)
- [Unitree SDK2 Python](https://github.com/unitreerobotics/unitree_sdk2_python)
- [Unitree Robotics](https://www.unitree.com//)

## Support

For issues or questions:
1. Check the configuration in `config.yaml`
2. Refer to robot-specific documentation in `unitree_robots/`
3. Review MuJoCo and Unitree SDK2 official documentation

---

**Last Updated:** November 2024

**Compatible with:**
- MuJoCo 4.0+
- Unitree SDK2 Python
- Python 3.8+
