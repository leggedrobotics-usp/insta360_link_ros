# Insta360 Link ROS 2

This repository provides an Insta360 Link camera stream and PTZ control for ROS 2 Humble. See the [package README](package/README.md) for the original standalone launch and interfaces.

On this camera-service branch the existing `insta360_link_ros` package lives in `package/` alongside `insta360_link_ros_interfaces/`. Place the repository under a workspace's `src/` and run `colcon build` from the workspace root. The sibling layout lets colcon discover both packages. The original single-package layout and usage continue on `main`.

### Managed camera service

Build both packages with ROS 2 Humble. Use the Link's capture-node by-id path for `INSTA360_DEVICE`, `2160p` or `1080p` for `INSTA360_RESOLUTION`, and set the session root and mount configuration. The branch root `dds/loopback.xml` is the Fast DDS loopback and shared-memory profile. Run the camera and MCAP recorder in the same private IPC namespace and use the same session mount.

```sh
source install/setup.bash
export ROS_DOMAIN_ID=93 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE=/path/to/loopback.xml
export CAMERA_SESSION_ROOT=/path/to/camera-sessions CAMERA_MOUNTS=/path/to/mounts.json
export CAMERA_LOCK_DIR=/path/to/camera-runtime CAMERA_RECORDER_SOCKET=/path/to/camera-runtime/record.sock
export INSTA360_DEVICE=/dev/v4l/by-id/usb-Insta360_Insta360_Link-video-index0
ros2 run insta360_link_ros insta360_owner insta360 ros2 launch insta360_link_ros camera_service.launch.py
```

The mount JSON has `theta_link` and `insta360_base` entries with XYZ `translation` and XYZW `rotation`. Use the MCAP recorder entry point supplied by `theta_x_ros` for recordings. A launch without the recorder can take stills from the stream. The Linux arm64 image installs the managed launch and its video dependencies. Stop recordings before stopping the launch.

The `/insta360/capture`, `/insta360/record/start`, `/insta360/record/stop` and `/insta360/preview/lease` services require an origin. Omit the session ID to use a dated session directory. The name `unassigned` is reserved. A still and any MCAP recording use the camera's native JPEG frames. Each still's JSON includes the published frame stamp in `frame_stamp_ns`. Status is on `/insta360/status`. A local DDS client can request one decoded image via `/insta360/decoded/request`.

Only `operator` and `mission` can start a recording. `RecordStart` and `RecordStop` both carry a `holder` string. A mission start requires a holder. To stop a mission recording as its holder, send the same origin, session ID and holder. An operator can stop any active recording, with or without a holder or session ID. Recordings have no lease timer. Restart consumers after rebuilding them against the updated interfaces.

An unconfirmed stop is retried by the service. A completed stop reports the session directory, with a reason if the capture was incomplete. The service keeps a pending recording across launch restarts and checks the recorder's instance on the shared runtime mount. Stream loss triggers a stop with failure metadata. Recorder exit also marks the recording incomplete. The recorder reports its write errors on stop. The instance check identifies a running recorder process, while an explicit stop can confirm the bag's disposition. A camera process exit shuts down the managed launch.

The integer launch argument and node parameter `pose_clock_offset_uncertainty_ns` configure the allowance on the pose source stamp. Use the default `0` on a shared host. The kernel clock's maximum error remains in the metadata's clock state. Session logs, stills and JSON use mode `0640` and inherit the session directory's group. The container checks Jetson libraries and plugins by default. Fixtures can set `JETSON_CHECK=0` with `CAMERA_TEST_MODE=1`.

Use `/insta360/ptz/execute` for a PTZ command with origin and holder, or to acquire and release an operator hold. Joint names, radians, signs, limits and wake handling follow the [standalone package reference](package/README.md). The extra `zoom` target accepts an integer in device units. The camera's legacy `/insta360/ptz/command` is a trusted operator adapter without a holder. It is local DDS only. Keep it out of rosbridge exports. An active operator hold excludes it. Ending a PTZ hold leaves the gimbal in its current pose.

## Fake camera for simulation

`fake/insta360_link_fake` serves `/insta360/capture_views` (`insta360_link_ros_interfaces/srv/CaptureViews`) with no camera, so a routine executor can be tested in simulation and later run unchanged against the real service. It depends only on `insta360_link_ros_interfaces`, `rclpy`, `sensor_msgs`, NumPy and OpenCV. A matching fake for `/theta/capture` lives in the `theta_x_ros` repository; run either one alone or both together.

### Build and run

Put this repository in a ROS 2 Humble workspace's `src/`, then:

```sh
sudo apt install python3-opencv python3-numpy
colcon build --packages-select insta360_link_ros_interfaces insta360_link_fake
source install/setup.bash
ros2 run insta360_link_fake fake_capture_views
```

### The call

Each view has a `label` (`left`, `front` or `right`), a `cradle_id`, a `pan_rad` (NaN selects the label's preset: left 90°, front 0°, right -90°), a `tilt_rad` (positive looks down) and a `tilt_source` (`corridor`, `stop_override` or `lidar`). The request also takes `origin` (`mission` or `operator`), a non-empty `session_id`, a `stop_id` and `nearest_first`. `settle_tolerance_rad` and `timeout_s` are accepted and ignored by the fake.

```sh
ros2 service call /insta360/capture_views insta360_link_ros_interfaces/srv/CaptureViews \
  "{origin: mission, session_id: test_routine, stop_id: goal_1, nearest_first: true,
    views: [{label: left, cradle_id: H0405071, pan_rad: .nan, tilt_rad: 0.2, tilt_source: corridor},
            {label: right, cradle_id: H0405081, pan_rad: .nan, tilt_rad: 0.2, tilt_source: corridor}]}"
```

The reply has one result per view in the order taken, with the saved `file` (the file name inside the session folder, as the real service gives it), the commanded angles, a reading equal to the command, `settled` true and `settle_s` equal to the view delay.

### Images, files and delays

| Parameter | Default | Meaning |
| --- | --- | --- |
| `left_image_topic`, `right_image_topic` | `/left_camera/image`, `/right_camera/image` | `sensor_msgs/Image` saved for that side |
| `front_image_topic` | empty | image for `front`; empty means a placeholder |
| `frame_wait_s` | 1.0 | a frame older than this counts as missing |
| `view_delay_s` | 3.0 | time per view, close to the real camera |
| `output_dir` | `~/fake_camera_captures` | stills go to `<output_dir>/<session_id>/` |
| `max_views` | 6 | views allowed per call |

Without a recent frame the fake saves a grey placeholder with the label, cradle, stop, session and time drawn on it, without adding to the delay when the delay is longer than `frame_wait_s`. Each JPEG has a JSON beside it, named `<file>.json`, with the request, the commanded angles and `"fake": true`. A two-view call takes about 6 s with the defaults.

Requests are checked first and refused at once with a `reason`: an origin other than `mission` or `operator`, an empty or invalid session ID (as on the camera: up to 128 letters, digits, `_`, `.` or `-`, starting with a letter or digit, and not `unassigned`), an unknown label or tilt source, a non-finite tilt, or a view count out of range. A second call while a sequence runs is refused as `busy`.

### Faults

- `fail_labels:=[left]` does not save the named views: their result has `saved` false and an `error`, the call's `success` is false, and the other views are saved.
- `fail_call:=true` saves the views but returns `success` false.
- `extra_delay_s:=20.0` adds a delay before the first view, longer than a 15 s client timeout.

```sh
ros2 run insta360_link_fake fake_capture_views --ros-args -p view_delay_s:=1.0 -p fail_labels:="[left]"
```

### Testing a routine stop

With the routine executor, the simulation and this fake running, send a routine with one stop that has a cradle on each side:

```sh
ros2 action send_goal --feedback /execute_routine am_navigation/action/ExecuteRoutine \
  "{routine_name: fake_camera_test,
    goal_points: [{goal_id: goal_1, x: 1.0, y: 0.0, yaw: 0.0,
                   cradles: [{patio: H04, ala: 5, coluna: 7, side: left},
                             {patio: H04, ala: 5, coluna: 8, side: right}]}]}"
```

The stop should make one `capture_views` call with a `left` and a `right` view, and both stills appear under `~/fake_camera_captures/fake_camera_test/`. Change the goal to match your map.
