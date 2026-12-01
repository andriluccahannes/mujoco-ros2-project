FROM ros:humble-ros-base-jammy

WORKDIR /ws
COPY ros2_ws/src/task_planner/package.xml src/task_planner/package.xml
COPY ros2_ws/src/object_detection_interfaces/package.xml src/object_detection_interfaces/package.xml
COPY ros2_ws/src/mujoco_sim_msgs/package.xml src/mujoco_sim_msgs/package.xml

RUN apt-get update \
    && rosdep update --rosdistro humble \
    && rosdep install --from-paths src --ignore-src --rosdistro humble -y \
    && rm -rf /var/lib/apt/lists/*

COPY ros2_ws/src/ src/

RUN . /opt/ros/humble/setup.sh \
    && colcon build --packages-up-to task_planner

CMD ["bash", "-c", "source /ws/install/setup.bash && exec ros2 run task_planner task_planner"]
