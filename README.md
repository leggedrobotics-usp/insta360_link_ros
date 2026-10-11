# insta360_link_ros

ROS 2 Humble driver for the **Insta360 Link** PTZ webcam (USB `2e1a:4c01`):

- **Stream:** `gscam` in JPEG passthrough, restarted automatically if the camera stops.
- **PTZ:** pan, tilt and zoom through V4L2, with an estimated joint state.
- **Teleop:** Foxglove Teleop panel or a gamepad.
- **TF:** mount → pan → tilt → optical frame.

## Requirements

```bash
sudo apt install ros-humble-gscam gstreamer1.0-plugins-good v4l-utils \
  ros-humble-joy ros-humble-teleop-twist-joy ros-humble-foxglove-bridge \
  ros-humble-xacro ros-humble-robot-state-publisher
```

The user needs read access to the camera (`video` group) and, for a gamepad, to `/dev/input` (`input` group).
In Docker, add `--group-add video --group-add "$(getent group input | cut -d: -f3)"`.

## Build

```bash
cd ~/ros2_ws/src && git clone git@github.com:leggedrobotics-usp/insta360_link_ros.git
cd ~/ros2_ws && colcon build --packages-select insta360_link_ros && source install/setup.bash
```

## Run

```bash
# Stream, PTZ, TF, Foxglove bridge and teleop
ros2 launch insta360_link_ros operator.launch.py

# The same with an Xbox gamepad: hold LB and use the left stick
ros2 launch insta360_link_ros operator.launch.py joy:=true

# 4K stream
ros2 launch insta360_link_ros operator.launch.py resolution:=2160p

# Stream only
ros2 launch insta360_link_ros stream.launch.py

# Stream, PTZ and TF with the camera mounted on a robot
ros2 launch insta360_link_ros bringup.launch.py parent:=base_link \
  mount_xyz:="0.10 0 0.25" mount_rpy:="0 0 0"
```

Foxglove: connect to `ws://<robot-ip>:8765` and show `/insta360/camera/image_raw/compressed`.
For the Teleop panel, set the topic to `/insta360/ptz/cmd_vel` and the publish rate to **20 Hz**
(below 10 Hz the camera stops between messages).

Main launch arguments: `resolution` (`1080p`, `2160p`), `device`, `parent`, `mount_xyz`, `mount_rpy`,
`mock`, `mock_bag`, `joy`, `foxglove`, `foxglove_port`. All node parameters are in [`config/insta360.yaml`](config/insta360.yaml).

## Without a camera

`mock:=true` runs the same topics with no camera, for testing an application:

```bash
# Synthetic view: a grid labelled in pan/tilt degrees that moves with the PTZ commands
ros2 launch insta360_link_ros operator.launch.py mock:=true

# The same, with a recorded bag's image shown at the home pose (pan 0, tilt 0)
ros2 launch insta360_link_ros operator.launch.py mock:=true mock_bag:=<bag directory>
```

The mock publishes the image, `camera_info`, joint states, `ptz/moving` and TF, and follows
`/insta360/ptz/cmd_vel` and `/insta360/ptz/command` with the real motion limits and speeds.
Zoom is not simulated. A bag can also be replayed as is: `ros2 bag play --loop <bag directory>`.

## Topics

| Topic | Type | Use |
| :--- | :--- | :--- |
| `/insta360/camera/image_raw/compressed` | `sensor_msgs/CompressedImage` | JPEG image |
| `/insta360/camera/camera_info` | `sensor_msgs/CameraInfo` | Camera info |
| `/insta360/ptz/command` | `sensor_msgs/JointState` | Absolute pan/tilt in radians (input) |
| `/insta360/ptz/cmd_vel` | `geometry_msgs/Twist` | Velocity teleop: `angular.z` pans, `linear.x` tilts (input) |
| `/insta360/joint_states` | `sensor_msgs/JointState` | Estimated pan/tilt |
| `/insta360/ptz/moving` | `std_msgs/Bool` | True while the head may be moving |

## Examples

```bash
# Look 45 deg right
ros2 topic pub --once /insta360/ptz/command sensor_msgs/msg/JointState \
  '{name: [insta360_pan_joint, insta360_tilt_joint], position: [-0.7854, 0.0]}'

# Look 20 deg down
ros2 topic pub --once /insta360/ptz/command sensor_msgs/msg/JointState \
  '{name: [insta360_tilt_joint], position: [0.3491]}'

# Zoom (100..400)
ros2 param set /insta360/insta360_ptz zoom 200
```

## Frames and pose

```
<parent> -> insta360_mount_link -> insta360_pan_link -> insta360_tilt_link -> insta360_optical_frame
```

The optical frame is Z forward, X right, Y down; joints follow REP-103 (yaw = -pan, pitch = -tilt).

- `/insta360/joint_states` is an **estimate** from the commands and a motion model; the camera does not report its pose.
- While `/insta360/ptz/moving` is `true`, do not use the TF for images taken in that window.
- After start-up or a stream drop the pose is unknown: a joint is not published, so its TF is missing, until it is commanded once.

## Limitations

- One Link per robot: the camera has no USB serial number, so the `by-id` device path is unique only with one Link attached.
- The angle scale is nominal: do not use PTZ angles for precise geometry.
- PTZ commands act only while the stream is open; the camera parks a few seconds after the stream closes.

## Calibration

No calibration is included, so `camera_info` has no intrinsics. Put a file named
`calibration/insta360_<resolution>.yaml` (for example `insta360_1080p.yaml`, `camera_name: insta360_link`)
in the package and rebuild. The focus is locked so a calibration stays valid; it holds only at zoom 100.
