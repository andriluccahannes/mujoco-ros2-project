FROM ros:humble-ros-base-jammy

WORKDIR /ws
COPY ros2_ws/src/ src/

RUN apt-get update \
    && apt-get install -y --no-install-recommends tini xauth xvfb \
    && rosdep update --rosdistro humble \
    && rosdep install --from-paths src --ignore-src --rosdistro humble -y \
    && rm -rf /var/lib/apt/lists/*

RUN . /opt/ros/humble/setup.sh \
    && colcon build --packages-up-to object_detection

# The OpenCV preview currently requires a display even in a headless container.
CMD ["tini", "-g", "--", "xvfb-run", "-a", "bash", "-c", "source /ws/install/setup.bash && exec ros2 run object_detection opencv_detector"]
