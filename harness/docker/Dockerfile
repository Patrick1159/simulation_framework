# SCOT simulation image: ROS Noetic + Gazebo + TurtleBot3/D435 + FastSAM/CLIP (GPU).
# Image holds dependencies only. Source (simulation_framework), FastSAM weights and the CLIP cache are mounted by run.sh.
FROM osrf/ros:noetic-desktop-full

ARG UID=1000
ARG GID=1000
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git wget curl ca-certificates tmux xvfb x11-utils mesa-utils \
        python3-pip python3-catkin-tools python3-rosdep python3-tk \
        ros-noetic-turtlebot3-description ros-noetic-turtlebot3-msgs \
        ros-noetic-gazebo-ros-pkgs ros-noetic-gazebo-ros-control \
        ros-noetic-navigation ros-noetic-pcl-ros ros-noetic-pcl-conversions \
        ros-noetic-vision-msgs ros-noetic-tf2-sensor-msgs ros-noetic-tf-conversions \
        ros-noetic-image-transport-plugins ros-noetic-realsense2-description \
        ros-noetic-xacro ros-noetic-robot-state-publisher ros-noetic-rviz \
        libgsl-dev libomp-dev \
        ros-noetic-twist-mux ros-noetic-velodyne-description ros-noetic-hector-gazebo-plugins \
        ros-noetic-gmapping ros-noetic-rosdoc-lite ros-noetic-derived-object-msgs ros-noetic-costmap-converter \
        ros-noetic-diff-drive-controller ros-noetic-joint-state-controller ros-noetic-robot-localization \
        ros-noetic-interactive-marker-twist-server ros-noetic-joy ros-noetic-teleop-twist-joy \
    && rm -rf /var/lib/apt/lists/*

# System python (3.8) runs the MPC nodes. casadi 3.5.5 matches the omen `mpc_planner` env.
RUN pip3 install --no-cache-dir casadi==3.5.5

# Python 3.9 env for the perception nodes. Same versions as the omen `fastsam` env (torch 2.7.1+cu118, driver 535 supports it).
RUN wget -q https://github.com/conda-forge/miniforge/releases/latest/download/Miniforge3-Linux-x86_64.sh -O /tmp/mf.sh \
    && bash /tmp/mf.sh -b -p /opt/conda && rm /tmp/mf.sh \
    && /opt/conda/bin/conda create -y -n scot python=3.9 && /opt/conda/bin/conda clean -afy
ENV SCOT_PY=/opt/conda/envs/scot/bin/python
# torch wheels are pre-downloaded on the host into docker/wheels/ (a 2 GB wheel does not survive network resets inside docker build).
COPY wheels /tmp/wheels
RUN $SCOT_PY -m pip install --no-cache-dir --no-index --find-links /tmp/wheels torch==2.7.1 torchvision==0.22.1 && rm -rf /tmp/wheels
RUN $SCOT_PY -m pip install --no-cache-dir --retries 10 --timeout 120 numpy==1.26.4 scipy==1.13.1 pandas==2.3.3 matplotlib==3.9.4 \
        opencv-python-headless pyyaml casadi==3.7.2 rospkg catkin_pkg empy ftfy regex tqdm pillow seaborn thop psutil \
    && $SCOT_PY -m pip install --no-cache-dir --retries 10 --timeout 120 git+https://github.com/openai/CLIP.git

# acados for T-MPC (src/mpc_planner). Same commit as omen ~/third_party/acados (v0.4.1-50).
ENV ACADOS_SOURCE_DIR=/opt/acados
ENV LD_LIBRARY_PATH=/opt/acados/lib
RUN git clone https://github.com/acados/acados.git $ACADOS_SOURCE_DIR \
    && cd $ACADOS_SOURCE_DIR && git checkout c48cf1135 && git submodule update --recursive --init \
    && mkdir build && cd build && cmake -DACADOS_SILENT=ON .. && make install -j$(nproc) \
    && wget -q https://github.com/acados/tera_renderer/releases/download/v0.0.34/t_renderer-v0.0.34-linux -O $ACADOS_SOURCE_DIR/bin/t_renderer \
    && chmod +x $ACADOS_SOURCE_DIR/bin/t_renderer

# Python 3.8 env that generates the T-MPC solver. Same versions as the omen `mpc_planner` env.
ENV MPC_PY=/opt/conda/envs/mpc_planner/bin/python
RUN /opt/conda/bin/conda create -y -n mpc_planner python=3.8 && /opt/conda/bin/conda clean -afy \
    && $MPC_PY -m pip install --no-cache-dir --retries 10 --timeout 120 casadi==3.5.5 numpy==1.19.5 scipy==1.10.1 matplotlib==3.6.0 \
        pyyaml Cython future-fstrings requests rospkg catkin_pkg empy \
    && $MPC_PY -m pip install --no-cache-dir --retries 10 --timeout 120 -e $ACADOS_SOURCE_DIR/interfaces/acados_template

# FastSAM source lives where the code expects it (/home/user/FastSAM); weights are mounted at runtime.
RUN groupadd -g $GID user && useradd -m -u $UID -g $GID -s /bin/bash user \
    && git clone --depth 1 https://github.com/CASIA-IVA-Lab/FastSAM.git /home/user/FastSAM \
    && mkdir -p /home/user/.cache/clip /ws && chown -R user:user /home/user /ws $ACADOS_SOURCE_DIR

# Superseded by ENV SCOT_PERCEPTION_PY / SCOT_FASTSAM_DIR below (repo now uses env-based launch-prefix); remove after integration test.
# Shebangs in the repo point at old conda paths. Map all of them to the one py3.9 env (stopgap, the real fix is in the repo).
RUN for p in /home/user/miniconda3/envs/oa /home/patrick/miniconda3/envs/ros-noetic /home/patrick/miniconda3/envs/fastsam /home/cius/miniconda3/envs/DOA; do \
        mkdir -p $(dirname $p) && ln -s /opt/conda/envs/scot $p; done

# Late additions go here so earlier heavy layers stay cached.
RUN $SCOT_PY -m pip install --no-cache-dir --retries 10 --timeout 120 requests
# Superseded by ENV SCOT_FASTSAM_DIR; remove after integration test.
# v1 config_manager.py hardcodes /home/patrick/FastSAM (stopgap, the real fix is in the repo).
RUN ln -s /home/user/FastSAM /home/patrick/FastSAM

ENV SCOT_PERCEPTION_PY=/opt/conda/envs/scot/bin/python SCOT_FASTSAM_DIR=/home/user/FastSAM

USER user
WORKDIR /ws
RUN echo 'source /opt/ros/noetic/setup.bash; [ -f /ws/devel/setup.bash ] && source /ws/devel/setup.bash' >> /home/user/.bashrc
CMD ["bash"]
