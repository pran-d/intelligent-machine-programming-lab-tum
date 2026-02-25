# IMPL Task-Board Manipulation — Group 3

This project aims to solve the task-board exercise using a **Franka FR3** robot and an **Intel RealSense** depth camera.

> **Note:** Due to time constraints and limited access to the physical robotic hardware, we were unable to integrate and test the physical manipulation phases (the speed and light tests). However, we successfully designed, implemented, and tested a **perception pipeline** — detecting the task board, locating the blue button in the image, and transforming the detected coordinates into the robot's base frame. Given more hardware time, this perception node can be fed directly into the MoveIt 2 `MoveGroup` interface to execute the physical tasks.

---

## Challenge Description

| Challenge | Description |
|-----------|-------------|
| **Board Detection** | Detect the task board inside the camera frame. |
| **Speed Test** | Press the blue button, release it, then press the red button as fast as possible. |
| **Light Test** | After releasing the red button, one arbitrary button (red or blue) is illuminated — the robot must press it. |

---

## System Architecture

The pipeline is split into three stages:

1. **Task-Board Localisation** — Subscribes to the RealSense colour feed and identifies the boundaries of the task board using grayscale thresholding and contour detection.
2. **Target Detection** — Applies an HSV colour mask on the localised board region to isolate and detect individual buttons (blue / red).
3. **Coordinate Transformation** — Extracts the 2D pixel coordinates, pairs them with aligned depth data, and uses `tf2` to transform from the camera's optical frame into the robot's base frame (`base`).

### Raw Camera Feed vs. Processed Detection Output

| Raw camera image | Processed image with blue-button detection |
|:-:|:-:|
| <img src="report/images/Raw Image_screenshot_19.01.2026.png" width="100%"> | <img src="report/images/Processed Image_screenshot_19.01.2026.png" width="100%"> |

### System Screenshots

<details>
<summary><b>Click to expand full-desktop screenshots</b></summary>

#### RViz Visualisation of RealSense image in base frame
<img src="report/images/Screenshot from 2026-01-19 15-59-01.png" width="90%">

#### Blue button detection running
<img src="report/images/Screenshot from 2026-01-19 17-02-23.png" width="90%">
<img src="report/images/Screenshot from 2026-01-19 17-03-07.png" width="90%">


#### Camera Intrinsics from RealSense, set in `rectangle_detector.py`
<img src="report/images/Screenshot from 2026-01-19 17-04-31.png" width="90%">

</details>

---

## Package Contents

```
simple_perception/
├── package.xml
├── setup.py
├── setup.cfg
├── resource/
│   └── simple_perception
└── simple_perception/
    ├── __init__.py
    ├── rectangle_detector.py      # Blue-button detector + 3-D transform
    └── board_fov_monitor.py       # Board FoV verification node
```

### Node Descriptions

| Node | Entry Point | Purpose |
|------|-------------|---------|
| `rectangle_detector` | `ros2 run simple_perception rectangle_detector` | Detects the blue button via HSV masking, retrieves depth, and publishes a `blue_button_frame` TF in the robot base frame. |
| `board_fov_monitor` | `ros2 run simple_perception board_fov_monitor` | Continuously checks whether the task board is visible and fully within the camera's field of view. Publishes `board_in_fov` (`std_msgs/Bool`) and an annotated debug image. |

---

## Setup Instructions

### 1. Source ROS 2 Humble

```bash
source /opt/ros/humble/setup.bash
```

### 2. Create & Populate Workspace

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
```

Clone the required Franka packages (see [franka.repos](franka.repos)):

```bash
vcs import < franka.repos
```

Copy or symlink the `simple_perception` package into `src/`:

```bash
cp -r <path-to>/simple_perception ~/ros2_ws/src/
```

Also ensure the `realsense2_camera` package is installed:

```bash
sudo apt install ros-humble-realsense2-camera
```

### 3. Build

First full build:

```bash
cd ~/ros2_ws
colcon build --symlink-install
```

Subsequent rebuilds (perception only):

```bash
colcon build --packages-select simple_perception
```

### 4. Source the Overlay

```bash
source ~/ros2_ws/install/setup.bash
```

---

## Running the Perception Pipeline

Open **four terminals** (source the workspace in each).

**Terminal 1 — RealSense Camera Driver:**

```bash
ros2 launch realsense2_camera rs_launch.py
```

**Terminal 2 — RViz 2 (optional, for visualisation):**

```bash
ros2 run rviz2 rviz2
```

**Terminal 3 — Franka Bringup:**

Launch the Franka bringup node with the robot IP and the `move_to_start` controller.

**Terminal 4 — Static TF (hand → camera):**

Publish the hand-eye calibration transform so the `base → camera_depth_optical_frame` chain is complete:

```bash
ros2 run tf2_ros static_transform_publisher \
  0.04942707 -0.03909064 0.05819646 \
  0.002116072405098864 0.002824207288523506 0.7116453569847929 0.7025300221148947 \
  <fr3_hand_link> camera_depth_optical_frame
```

> Replace `<fr3_hand_link>` with the actual hand-link frame name on your setup (e.g. `fr3_hand` or `panda_hand`).

**Terminal 5 — Perception Nodes:**

```bash
# Blue-button detector
ros2 run simple_perception rectangle_detector

# Board FoV monitor (run in a separate terminal)
ros2 run simple_perception board_fov_monitor
```

---

## Executing Physical Manipulation with MoveIt 2

Once the perception pipeline outputs the exact coordinates of a target button in the robot's base frame, the manipulation strategy is:

1. **Pre-press waypoint** — Plan a collision-free path to a point a few centimetres directly above the button to avoid lateral collisions with the board.
2. **Linear press** — Execute a straight-line Cartesian move downward along the Z-axis (ideally under impedance control) to actuate the button without damaging the hardware.
3. **Retract** — Reverse along the same Cartesian path.
4. **Re-localise** — Move the arm back until the board is fully within the camera FoV (verified via `board_in_fov` topic), then re-run the perception pipeline for the next target.

The same HSV-masking approach, with adjusted colour ranges, applies for detecting red buttons and their illumination state.



## Team Members

| Name | Matriculation Number |
|------|---------------------|
| Pranav Debbad | 03813781 |
| Kanish Thiagarajan | 03814035 |
| Ege Palamutlu | 03732347 |