# PiPER PCB Probe

A robotic probing system for automated PCB electrical testing using AgileX PiPER X robotic arms and ROS 2.

The goal is to automate probe positioning and electrical measurements on PCBs. The project is designed around a dual-arm setup, with each arm carrying a test probe. Development and testing are currently performed with a single virtual arm before moving to physical hardware.

## Development Environment

- Ubuntu 22.04
- ROS 2 Humble
- MoveIt 2
- RViz 2
- Docker
- Python
- CadQuery / SolidWorks

The development environment runs on an Apple Silicon Mac through Docker. The target deployment platform is the D-Robotics RDK.

## Current Progress

- PiPER X robot model and MoveIt 2 integration
- Forward and inverse kinematics
- Joint-space and Cartesian trajectory planning
- Collision detection
- PCB test point positioning
- Probe approach and retraction
- Parametric probe mount design
- Automated motion planning and execution tests

The single-arm simulation has passed all nine initial verification tests. PCB probing is currently tested using virtual hardware, with the probe stopping above the board rather than making physical contact.

## Quick Start

Start Docker Desktop and run the following commands from the project directory:

```bash
./scripts/up.sh
./scripts/setup_sources.sh
./scripts/build.sh
```

Launch the PiPER X simulation:

```bash
./scripts/sim.sh --detach
```

Open RViz in your browser:

http://localhost:6080/vnc.html?autoconnect=1&resize=remote

In RViz, select the `arm` planning group under MotionPlanning. Move the interactive marker to a target pose and click **Plan & Execute**.

## PCB Probing Demo

Stop the standard arm simulation if it is running:

```bash
./scripts/sim.sh --stop
```

Run the probing demo:

```bash
./scripts/probe_demo.sh
```

The robot moves above a PCB test point, approaches it along the board normal, stops at a 2 mm clearance, and retracts along the same path.

To select another test point:

```bash
./scripts/probe_demo.sh --point TP3
```

Other available options:

```bash
# Hold the probe above the test point
./scripts/probe_demo.sh --dwell 3

# Plan without executing the trajectory
./scripts/probe_demo.sh --plan-only

# Test an obstructed approach path
./scripts/probe_demo.sh --variant blocked

# Test an unreachable PCB position
./scripts/probe_demo.sh --variant far_board
```

![PCB probing demo](docs/images/rviz_probe_tp1_stop.png)

## End Effector

A custom probe mount is being developed for the PiPER X wrist. Two mounting configurations are included:

- Flange-mounted probe holder
- Direct-mounted probe holder

The models are generated using CadQuery and exported as STEP files for further modification in SolidWorks.

![Probe mount](mechanical/export/flange/preview_flange.png)

Some mounting dimensions are based on the manufacturer's drawings and URDF geometry and still need to be verified against the physical arm.

See [mechanical/README.md](mechanical/README.md) for CAD generation and export instructions.

## Testing

Run the single-arm verification tests:

```bash
./scripts/test.sh
```

Run the PCB probing tests:

```bash
./scripts/probe_test.sh
```

Test results and simulation logs are stored in the `log/` directory.

The current simulation uses MoveIt 2 and ros2_control mock hardware. It does not model contact forces, friction, or electrical measurements.

## Repository Structure

```text
.
├── docker/            # Docker environment
├── scripts/           # Build, launch and test scripts
├── src/
│   └── pcb_probe/     # PCB probing tasks and configuration
├── mechanical/        # Probe mount CAD models
├── tests/             # Automated verification tests
├── docs/              # Technical documentation
├── compose.yaml
└── piper.repos        # External ROS package dependencies
```

## TODO

- [ ] Import PCB test point coordinates from KiCad
- [ ] PCB-to-robot coordinate calibration
- [ ] Automatic test point sequencing
- [ ] Dual-arm motion planning
- [ ] Inter-arm collision avoidance
- [ ] Physical probe integration
- [ ] Electrical measurement interface
- [ ] Contact detection and force control
- [ ] Deployment on the RDK

## Documentation

- [System Architecture](docs/ARCHITECTURE.md)
- [Development Progress](docs/PROGRESS.md)
- [PCB Probing](docs/PCB_PROBE.md)
- [End Effector Design](docs/END_EFFECTOR.md)
- [Robot Models](docs/ROBOT_MODELS.md)
- [Cloud Development](docs/CLOUD_SYNC.md)

## Dependencies

- [AgileX Arm ROS](https://github.com/agilexrobotics/agx_arm_ros)
- [AgileX Arm URDF](https://github.com/agilexrobotics/agx_arm_urdf)
- [pyAgxArm](https://github.com/agilexrobotics/pyAgxArm)
- [MoveIt 2](https://github.com/moveit/moveit2)
- [ROS 2](https://github.com/ros2/ros2)

## Note

This project is under active development. The current launch scripts are intended for virtual testing only. Physical hardware control and CAN communication should remain disabled until hardware integration and safety checks are completed.
