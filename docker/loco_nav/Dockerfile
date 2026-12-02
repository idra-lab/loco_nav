FROM osrf/ros:humble-desktop-full

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=humble
# print() of python nodes shows up immediately in ros2 launch output
ENV PYTHONUNBUFFERED=1

# Setup timezone
RUN apt-get update && apt-get install -y tzdata && \
    ln -fs /usr/share/zoneinfo/Etc/UTC /etc/localtime && dpkg-reconfigure -f noninteractive tzdata \
 && rm -rf /var/lib/apt/lists/*

# Install basics + Python3 + colcon
RUN apt-get update && apt-get install -y \
    locales git curl gnupg2 lsb-release build-essential wget cmake python3 python3-pip python3-dev \
    python3-colcon-common-extensions python3-rosdep python3-vcstool \
 && locale-gen en_US en_US.UTF-8 \
 && rm -rf /var/lib/apt/lists/*

# Simulation (Gazebo Classic 11), control, navigation and SLAM
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-gazebo-ros-pkgs \
    ros-humble-gazebo-ros2-control \
    ros-humble-gazebo-plugins \
    ros-humble-gazebo-msgs \
    ros-humble-ros2-control \
    ros-humble-ros2-controllers \
    ros-humble-xacro \
    ros-humble-robot-state-publisher \
    ros-humble-joint-state-publisher \
    ros-humble-joint-state-publisher-gui \
    ros-humble-tf2-ros \
    ros-humble-tf2-tools \
    ros-humble-tf-transformations \
    ros-humble-teleop-twist-keyboard \
    ros-humble-navigation2 \
    ros-humble-nav2-bringup \
    ros-humble-slam-toolbox \
    ros-humble-turtlebot3-gazebo \
    ros-humble-turtlebot3-description \
    ros-humble-rosbag2-py \
    ros-humble-rqt-graph \
    ros-humble-rqt-tf-tree \
    xterm \
 && rm -rf /var/lib/apt/lists/*

# PlanSys2 (PDDL-based task planning for ROS2)
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-plansys2-bringup \
    ros-humble-plansys2-msgs \
    ros-humble-plansys2-domain-expert \
    ros-humble-plansys2-problem-expert \
    ros-humble-plansys2-planner \
    ros-humble-plansys2-executor \
    ros-humble-plansys2-lifecycle-manager \
    ros-humble-plansys2-pddl-parser \
    ros-humble-plansys2-popf-plan-solver \
    ros-humble-plansys2-terminal \
    ros-humble-plansys2-tools \
    ros-humble-plansys2-core \
    ros-humble-popf \
 && rm -rf /var/lib/apt/lists/*

# Silence gzclient "[InsertModelWidget.cc] Missing model.config" errors: some turtlebot3_gazebo
# model folders are containers (sub-models / meshes) without a model.config
RUN for d in /opt/ros/humble/share/turtlebot3_gazebo/models/*/; do \
      [ -f "$d/model.config" ] || printf '<?xml version="1.0"?>\n<model>\n  <name>%s</name>\n  <version>1.0</version>\n  <sdf version="1.6">model.sdf</sdf>\n</model>\n' "$(basename "$d")" > "$d/model.config"; \
    done

# Python extras (keep numpy < 2: ROS Humble python bindings are built against numpy 1.x)
RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-scipy \
    python3-matplotlib \
    python3-termcolor \
    python3-tk \
    python3-yaml \
    python3-shapely \
 && rm -rf /var/lib/apt/lists/*

RUN pip3 install --no-cache-dir \
    "numpy<2" \
    pyclipper \
    pulp \
    "cvxpy==1.2.0" \
    quadprog

# utils
RUN apt-get update && apt-get install -y --no-install-recommends \
    gedit \
    gitg \
    git-cola \
    iputils-ping \
    net-tools \
    libfcl-dev libxext6 libxrender1 libxtst6 libxi6 libfreetype6 fonts-dejavu \
    libgl1-mesa-glx libgtk-3-0 \
 && rm -rf /var/lib/apt/lists/*

# colcon defaults: skip the ROS1-only packages that live in the loco_nav repo (real robot drivers, rescue_planner)
RUN mkdir -p /etc/colcon && printf 'build:\n  symlink-install: true\n  packages-ignore: [limo_base, limo_bringup, optitrack_interface, ydlidar_ros_driver, rescue_planner]\n' > /etc/colcon/defaults.yaml
ENV COLCON_DEFAULTS_FILE=/etc/colcon/defaults.yaml

# Source ROS automatically. Use single quotes to keep it literal and avoid expansion of empty $PYTHONPATH
RUN echo '#!/bin/bash' >> /etc/bash.bashrc && \
    echo 'source /opt/ros/humble/setup.bash' >> /etc/bash.bashrc && \
    echo '[ -f /usr/share/gazebo/setup.sh ] && source /usr/share/gazebo/setup.sh' >> /etc/bash.bashrc && \
    echo '[ -f /root/ros2_ws/install/setup.bash ] && source /root/ros2_ws/install/setup.bash' >> /etc/bash.bashrc && \
    echo 'export LOCONAV_DIR=/root/ros2_ws/src/loco_nav' >> /etc/bash.bashrc && \
    echo 'export PYTHONPATH=$PYTHONPATH:$LOCONAV_DIR/loco_planning/scripts' >> /etc/bash.bashrc && \
    echo 'export RCUTILS_COLORIZED_OUTPUT=1' >> /etc/bash.bashrc && \
    echo 'export HOSTCOMPUTER_IP=$(grep hostcomputer /etc/hosts | awk '\''{print $1}'\'')' >> /etc/bash.bashrc && \
    echo 'alias cb='\''cd /root/ros2_ws && colcon build && source install/setup.bash; cd -'\''' >> /etc/bash.bashrc && \
    echo 'alias pycharm='\''/root/pycharm/bin/pycharm.sh'\''' >> /etc/bash.bashrc
RUN chmod +x /etc/bash.bashrc

ENTRYPOINT []
# Start bash by default (interactive login shell)
CMD ["/bin/bash", "--login", "-i"]
