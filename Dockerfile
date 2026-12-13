FROM osrf/ros:humble-desktop

ENV DEBIAN_FRONTEND=noninteractive
ENV WIC_PROJECT_DIR=/app/WIC-2026
ENV NS3_DIR=/opt/ns-3-dev
ENV HEADLESS=true
ENV GZ_PARTITION=wic2026_docker
ENV PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION=python
ENV MPLCONFIGDIR=/tmp/matplotlib

# System dependencies + OSRF Gazebo Harmonic + ROS 2 Humble bridge + C++ toolchain for NS-3
RUN apt-get update && apt-get install -y --no-install-recommends \
    ca-certificates \
    curl \
    gnupg \
    lsb-release \
    pkg-config \
    procps \
    git \
    cmake \
    ninja-build \
    g++ \
    python3-pip \
    python3-colcon-common-extensions \
    && curl -fsSL https://packages.osrfoundation.org/gazebo.gpg \
       -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
       > /etc/apt/sources.list.d/gazebo-stable.list \
    && apt-get update && apt-get install -y --no-install-recommends \
    gz-harmonic \
    ros-humble-ros-gzharmonic \
    python3-gz-transport13 \
    python3-gz-msgs10 \
    && rm -rf /var/lib/apt/lists/*

# Build minimal NS-3 libraries required by uav_iot_ns3_server
RUN git clone --depth 1 --branch ns-3.49 https://gitlab.com/nsnam/ns-3-dev.git ${NS3_DIR} && \
    cd ${NS3_DIR} && \
    ./ns3 configure --build-profile=optimized \
      --enable-modules=core,network,mobility,propagation && \
    ./ns3 build && \
    rm -rf ${NS3_DIR}/.git

WORKDIR ${WIC_PROJECT_DIR}

# Python dependencies for SB3 SPOR & co-simulation (CPU-only PyTorch wheel)
COPY requirements.txt .
RUN pip3 install --no-cache-dir torch --index-url https://download.pytorch.org/whl/cpu && \
    pip3 install --no-cache-dir -r requirements.txt

# Copy project files
COPY . .

# Compile C++ NS-3 5G NR server and build ROS 2 workspace
RUN bash scripts/build_ns3_server.sh && \
    bash -c "source /opt/ros/humble/setup.bash && cd ${WIC_PROJECT_DIR}/ros2_ws && colcon build --packages-select uav_iot_relay"

EXPOSE 8080

CMD ["bash", "scripts/start_live.sh"]
