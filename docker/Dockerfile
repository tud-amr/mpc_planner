# Demo of T-MPC++ (tud-amr/mpc_planner, T-RO 2024/2025) on ROS 1 Noetic with the open Acados solver.
# Build from the repository root:
#   docker build -f docker/Dockerfile -t mpc-planner-demo .
# Demo (about 4 min, headless, no GPU):
#   docker run --init --rm --cpus=2 --memory=6g mpc-planner-demo
# One cell of the paper's Table II (method pedestrians runs real-time-factor):
#   docker run --init --rm --cpus=6 -v "$PWD/out:/out" mpc-planner-demo /opt/demo/run_cell.sh tmpcpp 12 40 1.0 /out
FROM ros:noetic-ros-base-focal@sha256:72b8bc59035dc0a5b8e07aae28c16caa84192971d72d207c72ed734fb1d5e97d
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential cmake git wget ca-certificates python3-pip python3-venv python3-catkin-tools \
    libgsl-dev libomp-dev libyaml-cpp-dev libeigen3-dev pkg-config python3-scipy python3-numpy \
    ros-noetic-gazebo-ros ros-noetic-gazebo-ros-control ros-noetic-gazebo-plugins \
    ros-noetic-hector-gazebo-plugins ros-noetic-controller-manager ros-noetic-diff-drive-controller \
    ros-noetic-joint-state-controller ros-noetic-interactive-marker-twist-server ros-noetic-joy \
    ros-noetic-teleop-twist-joy ros-noetic-topic-tools ros-noetic-twist-mux ros-noetic-robot-localization \
    ros-noetic-robot-state-publisher ros-noetic-xacro ros-noetic-urdf ros-noetic-lms1xx ros-noetic-sick-tim \
    ros-noetic-flir-camera-description ros-noetic-pointgrey-camera-description ros-noetic-velodyne-description \
    ros-noetic-cpr-onav-description ros-noetic-derived-object-msgs ros-noetic-message-filters \
    ros-noetic-dynamic-reconfigure ros-noetic-tf ros-noetic-tf2-ros ros-noetic-nav-msgs \
    ros-noetic-visualization-msgs ros-noetic-roslint \
 && rm -rf /var/lib/apt/lists/*

# Acados: the commit and the t_renderer that the authors pin in tud-amr/mpc_planner_ws (setup.sh).
RUN git clone -q https://github.com/acados/acados.git /acados && cd /acados \
 && git checkout -q c48cf1135b779fb4582358da89c119f7c481dcea \
 && git submodule update -q --recursive --init \
 && cmake -S . -B build -DACADOS_SILENT=ON && cmake --build build --target install -j2 \
 && wget -q -O bin/t_renderer https://github.com/acados/tera_renderer/releases/download/v0.0.34/t_renderer-v0.0.34-linux \
 && chmod +x bin/t_renderer && rm -rf build .git
ENV ACADOS_SOURCE_DIR=/acados LD_LIBRARY_PATH=/acados/lib

RUN python3 -m venv /venv && /venv/bin/pip install -q --no-cache-dir -U "pip<25" "setuptools<70" wheel \
 && /venv/bin/pip install -q --no-cache-dir numpy==1.19.5 scipy==1.10.1 casadi==3.5.5 pyyaml==6.0.2 matplotlib \
 && /venv/bin/pip install -q --no-cache-dir -e /acados/interfaces/acados_template

# Companion repositories of the README, at the commits used in this replication.
WORKDIR /ws/src
RUN get() { git clone -q "https://github.com/$1.git" "$3" && git -C "$3" checkout -q "$2" && rm -rf "$3/.git"; } \
 && get oscardegroot/ros_tools f2ff45830961db8d3d813ee4769f27eea708e989 ros_tools \
 && get tud-amr/guidance_planner 2c4188371e18e2fb3d083e0867b5e4d537a42860 guidance_planner \
 && get oscardegroot/DecompUtil b4211a130ada47d458105a3a29559d3f6caa52c4 DecompUtil \
 && get oscardegroot/pedestrian_simulator 3f1ad536a94ff56ec21ff0b349f0cb2cefc45e14 pedestrian_simulator \
 && get oscardegroot/pedsim_original 8b5d63483089faf8535bf51e2061cda2c773fd37 pedsim_original \
 && get oscardegroot/asr_rapidxml 16d1f87d7d5230995f72491d2b2da545065ebc08 asr_rapidxml \
 && get oscardegroot/roadmap d8fa9e728895b98c2bfaa0a59634c2e022d2859d roadmap \
 && get oscardegroot/jackal_simulator 70f32759a97c08829faa9f30805fee6b9ba2e9fa jackal_simulator

COPY . /ws/src/mpc_planner
RUN for p in mpc_planner ros_tools guidance_planner pedestrian_simulator; do (cd "$p" && python3 switch_to_ros.py 1); done \
 && python3 mpc_planner/docker/patch_clock.py mpc_planner \
 && cd mpc_planner && /venv/bin/python mpc_planner_jackalsimulator/scripts/generate_jackalsimulator_solver.py

WORKDIR /ws
RUN source /opt/ros/noetic/setup.bash \
 && catkin config --cmake-args -DCMAKE_BUILD_TYPE=Release \
 && catkin build -j2 -p2 --no-status mpc_planner_jackalsimulator

COPY docker/demo /opt/demo
RUN useradd -m -u 1000 demo && chmod +x /opt/demo/*.sh /opt/demo/*.py \
 && mkdir -p /out && chown demo /out && chmod 777 /out \
 && chmod -R a+rwX /ws/src/mpc_planner/mpc_planner_jackalsimulator/config
# Idle OpenMP threads must sleep: the planner starts 8 threads, and on few cores their busy waiting starves the rest.
ENV HOME=/home/demo OMP_WAIT_POLICY=passive
USER demo
WORKDIR /home/demo
CMD ["/opt/demo/run_demo.sh"]
