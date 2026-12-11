FROM osrf/ros:humble-desktop

ENV DEBIAN_FRONTEND=noninteractive
ENV WIC_PROJECT_DIR=/app/WIC-2026
ENV NS3_DIR=/opt/ns-3-dev
ENV HEADLESS=true
ENV GZ_PARTITION=wic2026_docker

# System dependencies + Gazebo ROS bridge + C++ toolchain for NS-3
RUN apt-get update && apt-get install -y --no-install-recommends \
    git \
    cmake \
    ninja-build \
    g++ \
    python3-pip \
    python3-colcon-common-extensions \
    ros-humble-ros-gz \
    && rm -rf /var/lib/apt/lists/*

# Build minimal NS-3 libraries required by uav_iot_ns3_server
RUN git clone --depth 1 https://gitlab.com/nsnam/ns-3-dev.git ${NS3_DIR} && \
    cd ${NS3_DIR} && \
    ./ns3 configure --build-profile=optimized \
      --enable-modules=core,network,mobility,propagation,internet,applications && \
    ./ns3 build && \
    rm -rf ${NS3_DIR}/.git

WORKDIR ${WIC_PROJECT_DIR}

# Python dependencies for SB3 SPOR & co-simulation
COPY requirements.txt .
RUN pip3 install --no-cache-dir -r requirements.txt

# Copy project files
COPY . .

# Compile C++ NS-3 5G NR server and build ROS 2 workspace
RUN bash scripts/build_ns3_server.sh && \
    bash -c "source /opt/ros/humble/setup.bash && cd ${WIC_PROJECT_DIR}/ros2_ws && colcon build --packages-select uav_iot_relay"

EXPOSE 8080

CMD ["bash", "scripts/start_live.sh"]
