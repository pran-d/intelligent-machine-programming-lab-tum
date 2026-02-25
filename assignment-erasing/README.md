# Erasing a Whiteboard Using Franka Panda

## Project Overview

This project implements a trajectory-teaching and trajectory-execution pipeline for erasing drawings on a whiteboard using the Franka Panda robot.
The system uses an interactive “teach” mode to manually guide the robot along the desired erasing path and automatically records:
- Joint positions (q)
- Timestamp for each recorded point

These recorded trajectories are later replayed using an execution controller that follows the taught motion.

Two custom controllers were developed in the `franka_erasing_controllers` package:
1. `impl_group3_erasing_teach` → Teach mode
2. `impl_group3_erasing_exec` → Execution mode

Watch the videos from our implementation here:
- [erasing demonstration](./results_g3/Erasing.mp4)

- [recoding / teaching](./results_g3/Recording.mp4)

## Trajectory Teaching

1. User physically guides the robot in a impedance mode.
2. Joint angles (q) are recorded continuously.
3. The time for every recorded point is saved to ensure consistent playback speed.
4. Recording continues until the user stops it.

## Trajectory Execution

1. Robot reads the saved trajectory file.
2. Uses timestamps to compute the correct playback rate, and to ensure time syncing between playback and recording.
3. At each control cycle, the closest time in the taught trajectory is selected.
4. Robot is commanded to follow the taught joint-space path.

## Consistent Start Pose

Both teaching and execution modes use: `move_to_start_example_controller`.
This guarantees that execution always begins from the same pose as teaching.

## Controller Configuration

To ensure the robot provides enough contact during erasing, we increased the joint impedance stiffness values slightly in `controllers.yaml`.
This makes the robot more consistent when replaying the motion and able to maintain light pressure on the whiteboard.
Only a minor increase was applied (no major behavioral changes), and the values remain within safe operational limits.

## Dependencies

This project relies on the official Franka ROS 2 packages. While `franka_bringup` and `franka_erasing_controllers` are modified and thus included in this repository, the following dependencies should be cloned from the official [franka_ros2](https://github.com/frankarobotics/franka_ros2) repository:

- `franka_msgs`
- `franka_hardware`
- `franka_semantic_components`
- `franka_robot_state_broadcaster`
- `franka_description`

You can clone them into your workspace `src` folder:

```bash
git clone https://github.com/frankarobotics/franka_ros2.git
```

## Usage

### Build

```bash
colcon build --packages-select franka_erasing_controllers
source install/setup.bash
```

### Run Teach Mode

To start recording a trajectory:

```bash
ros2 launch franka_bringup example.launch.py controller_name:=impl_group3_erasing_teach arm_id:=fr3 robot_ip:=<fci-ip>
```

### Run Execution Mode

To replay the recorded trajectory:

```bash
ros2 launch franka_bringup example.launch.py controller_name:=impl_group3_erasing_exec arm_id:=fr3 robot_ip:=<fci-ip>
```

## Authors
- Ege Palamutlu (03732347)
- Kanish Thiagarajan (03814035)
- Pranav Debbad (03813781)
