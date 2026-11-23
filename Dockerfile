FROM ros:humble-ros-base AS build
RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-colcon-common-extensions ros-humble-rosidl-default-generators && rm -rf /var/lib/apt/lists/*
WORKDIR /opt/camera_ws
COPY package/ src/insta360_link_ros/
COPY insta360_link_ros_interfaces/ src/insta360_link_ros_interfaces/
RUN . /opt/ros/humble/setup.sh && colcon build --merge-install

FROM ros:humble-ros-base
RUN apt-get update && apt-get install -y --no-install-recommends \
    gstreamer1.0-tools gstreamer1.0-plugins-base gstreamer1.0-plugins-good gstreamer1.0-plugins-bad \
    v4l-utils iproute2 procps python3-opencv ros-humble-gscam ros-humble-tf2-ros-py \
    ros-humble-rosbag2-py ros-humble-rosbag2-storage-mcap \
    ros-humble-xacro ros-humble-robot-state-publisher \
    && rm -rf /var/lib/apt/lists/*
COPY --from=build /opt/camera_ws/install/ /opt/camera_ws/install/
COPY dds/ /opt/camera/dds/
COPY container/start.sh /opt/camera/start.sh
ENV PYTHONUNBUFFERED=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ENTRYPOINT ["/opt/camera/start.sh"]
CMD ["/opt/camera_ws/install/lib/insta360_link_ros/insta360_owner", "insta360", "ros2", "launch", "insta360_link_ros", "camera_service.launch.py"]
