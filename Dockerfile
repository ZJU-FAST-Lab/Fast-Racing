# Fast-Racing (RAL 2021): SE(3) planner for drone racing in AirSim, headless replication image.
#
# Build:
#   docker build --progress=plain -t osrr/zju-fast-lab__fast-racing:demo .
# Run (downloads the Zhangjiajie track binary, 624 MB, into the mounted folder on first use):
#   docker run --rm --cpus=3 -e ROS_DOMAIN_ID=65 -e NVIDIA_VISIBLE_DEVICES=void \
#     -v <data>:/data osrr/zju-fast-lab__fast-racing:demo
# The demo starts the AirSim track without rendering (-nullrhi), the AirSim ROS bridge and global-map
# node, the CPU SE(3) planner, the trajectory server and the controller (no RViz), triggers the plan
# once and records the flight; see docker/run_demo.sh.

FROM osrf/ros:noetic-desktop-full

ENV DEBIAN_FRONTEND=noninteractive

# The image's ROS apt source (snapshots.ros.org) answers 403 Forbidden: use packages.ros.org with the
# current ROS signing key.
RUN rm -f /etc/apt/sources.list.d/ros1-snapshots.list /etc/apt/sources.list.d/ros1-latest.list \
    && apt-get update && apt-get install -y --no-install-recommends curl ca-certificates \
    && curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
       -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" \
       > /etc/apt/sources.list.d/ros1-latest.list \
    && apt-get update && apt-get install -y --no-install-recommends \
        libarmadillo-dev libyaml-cpp-dev unzip python3-msgpack \
        ros-noetic-octomap-ros ros-noetic-octomap-msgs ros-noetic-mavros ros-noetic-mavros-msgs \
        ros-noetic-tf2-sensor-msgs ros-noetic-tf2-geometry-msgs \
        libvulkan1 libxcursor1 libxrandr2 libxinerama1 libxi6 libxss1 libasound2 libpulse0 \
    && rm -rf /var/lib/apt/lists/*

COPY . /catkin_ws/src/Fast-Racing
# src/CMakeLists.txt upstream is a symlink to the Melodic toplevel.cmake (dangling on Noetic); the
# workspace below gets its own. The bundled so3 simulator and map generator are not used with AirSim, and
# uav_simulator/Utils/odom_visualization duplicates plan_manage/misc/odom_visualization (same package name).
RUN rm -f /catkin_ws/src/Fast-Racing/src/CMakeLists.txt \
    && for d in map_generator so3_control so3_disturbance_generator so3_quadrotor_simulator \
                Utils/odom_visualization Utils/multi_map_server; do \
         touch /catkin_ws/src/Fast-Racing/src/utils/uav_simulator/$d/CATKIN_IGNORE; done \
    && . /opt/ros/noetic/setup.sh \
    && cd /catkin_ws && catkin_make -DCMAKE_BUILD_TYPE=Release -j3

RUN useradd -m -u 1000 racer && chmod +x /catkin_ws/src/Fast-Racing/docker/*.sh /catkin_ws/src/Fast-Racing/docker/*.py \
    && mkdir -p /data && chown racer /data
ENV ROSCONSOLE_STDOUT_LINE_BUFFERED=1 PYTHONUNBUFFERED=1 DATA_DIR=/data
USER racer
WORKDIR /home/racer
CMD ["/catkin_ws/src/Fast-Racing/docker/run_demo.sh"]
