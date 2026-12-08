# bimanual_ros2

> **This is a fork of [unitreerobotics/unitree_ros2](https://github.com/unitreerobotics/unitree_ros2).**
> It adds ROS 2 packages for bimanual manipulation on the Unitree R1. Everything Unitree provides (message packages, examples, the original setup guide) is unchanged; see the [upstream README](https://github.com/unitreerobotics/unitree_ros2#readme) for those. This fork is not affiliated with or endorsed by Unitree Robotics.

This repository has two main parts:

- **AprilTag localization:** finds AprilTags in the R1's front camera and publishes each tag's pose as a TF frame.
- **Low-level controller:** stands the R1 up in a fixed pose, then moves individual joints to angles you send it.

All of the new code is in [cyclonedds_ws/src/biman/](cyclonedds_ws/src/biman/).

| Package | Contents |
|---|---|
| `biman_launch` | Launch files and the AprilTag config |
| `manipulation` | Low-level controller, joint move sequencer, `/lowstate` to `/joint_states` bridge |
| `image_processing` | Decodes the R1's H.264 front camera stream into ROS images, with camera calibration |
| `apriltag_ros` | AprilTag detector (git submodule of [christianrauch/apriltag_ros](https://github.com/christianrauch/apriltag_ros)) |
| `biman_msgs` | `AngleState`, `JointMove`, `JointMoveArray` messages |
| `r1_description` | R1 URDF and meshes (from [unitreerobotics/unitree_ros](https://github.com/unitreerobotics/unitree_ros)) |

## Requirements

- Ubuntu 24.04 with ROS 2 Jazzy (tested in WSL2)
- A Unitree R1 connected to the computer by Ethernet
- A stand the robot can hang from. The robot goes limp at one point in the low-level controller steps.

## Setup

### 1. Clone and build

```bash
git clone --recurse-submodules https://github.com/vvatel/bimanual_ros2.git
cd bimanual_ros2/cyclonedds_ws

source /opt/ros/jazzy/setup.bash
sudo apt install ros-jazzy-rmw-cyclonedds-cpp python3-av
rosdep install --from-paths src --ignore-src -y --skip-keys python3-av
colcon build --symlink-install
```

If you cloned without `--recurse-submodules`, run `git submodule update --init` before building. Otherwise `apriltag_ros` will be empty.

### 2. Connect to the robot

1. Connect the robot to your computer by Ethernet. Give that network interface a static IPv4 address on the robot's subnet, for example `192.168.123.99` with mask `255.255.255.0`.
2. Open [setup.sh](setup.sh) and change `NetworkInterface name="eth1"` to the interface the robot is on. Run `ip a` to find it. `setup.sh` finds the workspace on its own, wherever you cloned the repository.
3. From the repository root, run:

   ```bash
   source setup.sh
   ros2 topic list
   ```

   You should see the robot's topics, such as `/lowstate` and `/frontvideostream`. If they're missing, restart the ROS 2 daemon so it picks up the settings from `setup.sh`, then try again:

   ```bash
   pkill -9 -f "ros2cli.daemon" && ros2 daemon start
   ros2 topic list
   ```

   It can take a few tries before the topics show up.

Run `source setup.sh` in every new terminal.

### Docker (optional)

[Dockerfile](Dockerfile) and [docker-compose.yml](docker-compose.yml) build the same workspace in a ROS 2 Jazzy image:

```bash
docker compose build
docker compose run --rm biman                     # robot on eth1
DDS_IFACE=enp2s0 docker compose run --rm biman    # robot on a different interface
```

The container uses host networking, so the robot's interface has to be visible on the Docker host. On Windows, Docker Desktop can't see WSL's interfaces, so run Docker Engine inside the WSL distribution instead.

## AprilTag localization

```bash
ros2 launch biman_launch apriltag.launch.py
```

This launch file starts a three-step pipeline. Every topic is in the `/front_camera_optical_frame` namespace.

1. **`image_processing/image_translating_node`** decodes the robot's H.264 stream (`/frontvideostream`) into `translated_img` (grayscale), `translated_img/compressed` (color JPEG) and `camera_info`. It publishes at the full 1280×720 resolution, with the calibration from [calibration_720.yaml](cyclonedds_ws/src/biman/image_processing/calibration/calibration_720.yaml).
2. **`image_proc/rectify_node`** undistorts the image into `image_rect`.
3. **`apriltag_ros/apriltag_node`** detects tags in `image_rect`. It publishes them on `detections` and broadcasts a TF from `front_camera_optical_frame` to `tag36h11:<id>` for each tag it sees.

The detector is set up in [apriltag.yaml](cyclonedds_ws/src/biman/biman_launch/config/apriltag.yaml). The defaults are tag family 36h11 and a tag size of **0.20 m**, measured as the outer edge of the black border. If your tags are a different size, change `size`, or the distances will be wrong. You can also give specific tag IDs their own frame names and sizes under `tag:`.

| Launch argument | Default | Meaning |
|---|---|---|
| `namespace` | `front_camera_optical_frame` | Namespace for all camera topics |
| `apriltag_config` | `biman_launch/config/apriltag.yaml` | Detector parameter file |

To get tag poses relative to the robot's body, run this alongside the AprilTag launch file:

```bash
ros2 launch biman_launch r1_state.launch.py
```

It converts `/lowstate` to `/joint_states` and runs `robot_state_publisher` with the R1 URDF. Together with the AprilTag launch file, this gives a TF tree from `pelvis_link` through `front_camera_optical_frame` to each tag. To check a tag's pose:

```bash
ros2 run tf2_ros tf2_echo pelvis_link tag36h11:0
```

`low_level_control.launch.py` also starts these two nodes, so you don't need `r1_state.launch.py` while the controller is running.

To view the camera, open `/front_camera_optical_frame/translated_img/compressed` in `rqt_image_view`.

## Low-level controller

> ⚠️ The controller takes direct control of every motor. It locks the joints in place but does **not** balance the robot: nothing corrects for the robot tipping. Do these steps with the robot hanging on its stand.

### 1. Put the robot into debug mode

With the robot hanging on its stand, run:

```bash
ros2 topic pub --once /api/motion_switcher/request unitree_api/msg/Request "{header: {identity: {api_id: 1003}}}"
```

This turns off the robot's built-in joint control, and the robot goes limp.

When you're done, take it out of debug mode. This puts it in zero-torque mode:

```bash
ros2 topic pub --once /api/motion_switcher/request unitree_api/msg/Request "{header: {identity: {api_id: 1002}}, parameter: '{\"name\": \"ai\"}'}"
```

### 2. Start the controller

```bash
cd cyclonedds_ws
source install/setup.bash
ros2 launch biman_launch low_level_control.launch.py
```

This starts four nodes:

| Node | What it does |
|---|---|
| `manipulation/low_level_cmd` | Sends `/lowcmd` at 200 Hz. On the first `/lowstate` message, it moves from the robot's current pose to a standing pose over 3 s, gradually increasing joint stiffness. After that it holds the standing pose and moves any joint listed in `/desired_angles` to the angle given there. Each angle is limited to the joint's URDF limits minus a 0.1 rad margin, and joints move no faster than 1 rad/s. |
| `manipulation/joint_move` | Turns move sequences from `/input_moves` into `/desired_angles`, so joints move smoothly between angles (see below). |
| `manipulation/joint_states` | Converts `/lowstate` to `/joint_states` |
| `robot_state_publisher` | Publishes the URDF and `/joint_states` as TF |

The robot should move into its standing pose. Because its joints are locked, it can then stand without the stand. It will still fall if it's pushed or tipped, or if a joint move shifts its center of mass too far, for example a large waist or leg move or both arms reaching far forward.

**If the robot jitters and doesn't settle**, either it isn't in debug mode, or another low-level controller is still running from an earlier attempt. Look for a leftover controller with `pgrep -af low_level_cmd` and stop it. If that doesn't help, restart the computer so that every ROS 2 process is closed.

### 3. Send joint moves

Send a `biman_msgs/JointMoveArray` to `/input_moves`. It's a list of moves that run one after another:

```bash
ros2 topic pub --once /input_moves biman_msgs/msg/JointMoveArray \
  '{moves: [
     {joint_idxs: [18, 25], joint_angles: [80.0, 80.0], move_time: 2.0, pause_time: 1.0},
     {joint_idxs: [18, 25], joint_angles: [30.0, 30.0], move_time: 2.0, pause_time: 0.0}]}'
```

Each `JointMove` has four fields:

| Field | Meaning |
|---|---|
| `joint_idxs` | Motor indices of the joints to move (see the table below) |
| `joint_angles` | Target angle for each joint, in **degrees**, in the same order as `joint_idxs` |
| `move_time` | How long the move takes, in seconds. This sets the speed. |
| `pause_time` | How long to wait after this move before starting the next one, in seconds |

The joints in one move start and finish together, and each move starts and ends smoothly. Joints stay where the last move left them. Sending a new array cancels the sequence that's running and starts the new one from wherever the joints are at that moment. If any move in an array is invalid, the whole array is rejected and the current sequence keeps running.

To return every joint to the standing pose, send an empty array:

```bash
ros2 topic pub --once /input_moves biman_msgs/msg/JointMoveArray
```

Always include `--once`. Without it, `ros2 topic pub` sends the message once per second, and every copy restarts the sequence.

### Joint indices

These are from [r1_joints.py](cyclonedds_ws/src/biman/manipulation/manipulation/r1_joints.py). Joint limits come from the [R1 URDF](cyclonedds_ws/src/biman/r1_description/urdf/R1.urdf).

| Index | Joint | Index | Joint |
|---|---|---|---|
| 0 | left hip pitch | 6 | right hip pitch |
| 1 | left hip roll | 7 | right hip roll |
| 2 | left hip yaw | 8 | right hip yaw |
| 3 | left knee | 9 | right knee |
| 4 | left ankle pitch | 10 | right ankle pitch |
| 5 | left ankle roll | 11 | right ankle roll |
| 12 | waist roll | 13 | waist yaw |
| 15 | left shoulder pitch | 22 | right shoulder pitch |
| 16 | left shoulder roll | 23 | right shoulder roll |
| 17 | left shoulder yaw | 24 | right shoulder yaw |
| 18 | left elbow | 25 | right elbow |
| 19 | left wrist roll | 26 | right wrist roll |
| 29 | head pitch | 30 | head yaw |

Indices 14, 20, 21, 27 and 28 are for joints the R1 doesn't have.

## License

BSD 3-Clause, the same as upstream. See [LICENSE](LICENSE). The `apriltag_ros` submodule and `r1_description` come from other projects and keep their own licenses.
