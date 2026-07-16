FROM osrf/ros:jazzy-desktop-full

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-ros-gz \
    gettext-base \
    python3-pandas \
    python3-matplotlib \
    git \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace
COPY ws/src /workspace/ws/src

# robot_localization from source, patched for a sim-time startup deadlock
# (cra-ros-pkg/robot_localization#955, not yet released as of this writing):
# ekf_node and navsat_transform_node block forever on "Waiting for clock to
# start..." with use_sim_time enabled, because they wait on the clock
# inside their own constructor, before their executor is spinning to
# deliver the very /clock message that wait is blocking on.
RUN git clone --branch jazzy-devel --depth 1 \
    https://github.com/cra-ros-pkg/robot_localization.git \
    /workspace/ws/src/robot_localization
COPY docker/robot_localization_955.patch /tmp/robot_localization_955.patch
RUN cd /workspace/ws/src/robot_localization && \
    git apply /tmp/robot_localization_955.patch

RUN apt-get update && \
    . /opt/ros/jazzy/setup.sh && \
    cd /workspace/ws && \
    rosdep update && \
    rosdep install --from-paths src --ignore-src -r -y --rosdistro=jazzy && \
    colcon build --symlink-install --cmake-args -DBUILD_TESTING=OFF && \
    rm -rf /var/lib/apt/lists/*

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

RUN echo "source /opt/ros/jazzy/setup.bash" >> /root/.bashrc && \
    echo "source /workspace/ws/install/setup.bash" >> /root/.bashrc

ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "launch", "car_sim_bringup", "sim.launch.py"]
