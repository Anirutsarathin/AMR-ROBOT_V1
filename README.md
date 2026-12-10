# AMR V2.0

AMR V2.0 is a differential-drive autonomous mobile robot project targeting Gazebo simulation and physical deployment on Jetson. The robot uses two drive wheels, two caster wheels, LiDAR, an IMU, and wheel encoders for odometry. The initial mission is to travel autonomously from A to B and return to A using the existing hardware.

## Target environment

| Component | Target |
|---|---|
| Operating system | Ubuntu 22.04 LTS |
| ROS | ROS 2 Humble |
| Simulator | Gazebo Fortress 6.18.0 |
| Python | 3.10 |
| Microcontroller | Arduino Mega2560 |
| Deployment computer | NVIDIA Jetson (ARM64) |

## Repository layout

| Path | Purpose |
|---|---|
| `docs/` | Design and operating documentation |
| `legacy/` | Read-only reference for existing source code |
| `firmware/amr_mega2560/` | Arduino Mega2560 firmware |
| `ros2_ws/src/` | ROS 2 packages |
| `tools/encoder_test/` | Encoder measurement tools |
| `tools/motor_test/` | Motor test tools |
| `tools/pid_tuning/` | Tools for tuning with measured data |
| `tests/unit/` | Unit tests |
| `tests/simulation/` | Gazebo simulation tests |
| `tests/hardware/` | Physical hardware tests |
| `scripts/` | Project scripts |

Simulation and physical deployment will share ROS 2 interfaces. Keep platform-specific settings in configuration files and follow REP-103 for units and coordinate conventions and REP-105 for mobile robot frames.

## Factory simulation

AMR-011 provides the Gazebo factory world, keyboard teleoperation, and SLAM Toolbox mapping on ROS 2 Humble. The official simulation map for `v0.0.8` is [`factory_v2`](ros2_ws/src/amr_mapping/maps/factory_v2/README.md).

```bash
cd ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select amr_description amr_gazebo amr_localization amr_mapping
source install/setup.bash
ros2 launch amr_mapping mapping.launch.py
```

See the [factory mapping guide](docs/SLAM_MAPPING.md) for keyboard controls, the installed map path, A/B poses, and known simulation limitations. Physical hardware commands require explicit approval.

See the [project roadmap](docs/ROADMAP.md) for AMCL localization and the planned prototype factory map.
