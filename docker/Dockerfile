#
# PiPER X 開發鏡像（ROS 2 Humble / Ubuntu 22.04 / linux/arm64）
#
# 在官方 ros:humble-ros-base-jammy 之上加入：
#   - ROS 2 開發工具（colcon、vcstool、rosdep、pip）
#   - MoveIt 2、ros2_control / ros2_controllers、RViz 2（全部 apt arm64 二進位套件）
#   - pyAgxArm 官方 Python SDK（釘選 commit）
#   - noVNC 圖形介面（TigerVNC Xvnc + fluxbox + websockify），由 supervisord 管理
#
# 原始碼不打包進鏡像：/ws 由 compose 以 bind mount 掛載宿主機 /Users/q/piper_ws。

ARG BASE_IMAGE=ros:humble-ros-base-jammy
FROM ${BASE_IMAGE}

SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ARG DEBIAN_FRONTEND=noninteractive

# ---------------------------------------------------------------------------
# 0. （選用）apt 鏡像站。packages.ros.org 在部分網路非常慢（實測約 10 KB/s）。
#    鏡像站的 Release 檔仍以鏡像內建的 ROS / Ubuntu 官方 GPG 金鑰驗證簽章，不影響套件完整性。
#    參數留空 = 使用官方來源。只取 binary（移除 deb-src）以縮短 apt-get update。
#    另設定 apt 逾時 30 s / 重試 5 次：實測 ports.ubuntu.com 會出現 15 分鐘的連線卡死。
# ---------------------------------------------------------------------------
ARG ROS_APT_MIRROR=""
ARG UBUNTU_APT_MIRROR=""
RUN printf 'Acquire::Retries "5";\nAcquire::http::Timeout "30";\nAcquire::https::Timeout "30";\n' \
        > /etc/apt/apt.conf.d/80-piper-network \
    && sed -i 's/^Types: deb deb-src$/Types: deb/' /etc/apt/sources.list.d/ros2.sources \
    && if [ -n "${ROS_APT_MIRROR}" ]; then \
         sed -i "s#^URIs: .*#URIs: ${ROS_APT_MIRROR}#" /etc/apt/sources.list.d/ros2.sources; \
       fi \
    && if [ -n "${UBUNTU_APT_MIRROR}" ]; then \
         sed -i "s#http://ports.ubuntu.com/ubuntu-ports#${UBUNTU_APT_MIRROR}#g" /etc/apt/sources.list; \
       fi \
    && grep -h -E "^(URIs|Types):|^deb " /etc/apt/sources.list /etc/apt/sources.list.d/ros2.sources | sort -u

# ---------------------------------------------------------------------------
# 1. 基本工具與 locale（MoveIt 要求 LC_NUMERIC=en_US.UTF-8，否則參數解析失敗）
# ---------------------------------------------------------------------------
RUN apt-get update && apt-get install -y --no-install-recommends \
        locales tzdata ca-certificates curl git less nano vim-tiny \
        iproute2 iputils-ping procps psmisc can-utils ethtool \
        python3-pip python3-vcstool python3-colcon-common-extensions \
        python3-numpy python3-scipy python3-pytest python3-yaml \
    && locale-gen en_US.UTF-8 \
    && update-locale LANG=en_US.UTF-8 \
    && rm -rf /var/lib/apt/lists/*

ENV LANG=en_US.UTF-8 \
    LC_ALL=en_US.UTF-8 \
    LC_NUMERIC=en_US.UTF-8

# ---------------------------------------------------------------------------
# 2. ROS 2 套件：MoveIt 2、ros2_control、RViz 2 及 agx_arm_ros 依賴
#    清單來源：agx_arm_ros/src/*/package.xml 與官方 scripts/agx_arm_install_deps.sh
#    （官方腳本使用 ros-humble-moveit* / ros-humble-control* 萬用字元，這裡改為明確清單以便重現）
#    warehouse_ros_mongo 在 humble arm64 沒有 apt 套件，僅 db:=true 時需要，因此略過。
# ---------------------------------------------------------------------------
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-humble-moveit \
        ros-humble-moveit-configs-utils \
        ros-humble-moveit-ros-move-group \
        ros-humble-moveit-ros-visualization \
        ros-humble-moveit-ros-warehouse \
        ros-humble-moveit-ros-perception \
        ros-humble-moveit-simple-controller-manager \
        ros-humble-moveit-planners \
        ros-humble-moveit-kinematics \
        ros-humble-pilz-industrial-motion-planner \
        ros-humble-warehouse-ros-sqlite \
        ros-humble-ros2-control \
        ros-humble-ros2-controllers \
        ros-humble-ros2controlcli \
        ros-humble-controller-manager \
        ros-humble-joint-trajectory-controller \
        ros-humble-joint-state-broadcaster \
        ros-humble-gripper-controllers \
        ros-humble-control-msgs \
        ros-humble-trajectory-msgs \
        ros-humble-topic-tools \
        ros-humble-joint-state-publisher \
        ros-humble-joint-state-publisher-gui \
        ros-humble-robot-state-publisher \
        ros-humble-xacro \
        ros-humble-tf2-ros \
        ros-humble-tf2-tools \
        ros-humble-rviz2 \
        ros-humble-rviz-default-plugins \
        ros-humble-ament-lint-auto \
        ros-humble-ament-lint-common \
        ros-humble-ament-cmake-pytest \
    && rm -rf /var/lib/apt/lists/*

# ---------------------------------------------------------------------------
# 3. noVNC 圖形環境（純軟體渲染 Mesa llvmpipe，M2 Docker Desktop 無 GPU 直通）
# ---------------------------------------------------------------------------
RUN apt-get update && apt-get install -y --no-install-recommends \
        tigervnc-standalone-server tigervnc-common \
        novnc websockify supervisor fluxbox xterm x11-utils x11-xserver-utils \
        mesa-utils libgl1-mesa-dri libglx-mesa0 dbus-x11 fonts-dejavu-core \
    && rm -rf /var/lib/apt/lists/* \
    && ln -sf /usr/share/novnc/vnc.html /usr/share/novnc/index.html

# ---------------------------------------------------------------------------
# 4. pyAgxArm 官方 SDK（釘選 commit，python-can 等版本由 requirements 鎖定）
# ---------------------------------------------------------------------------
ARG PYAGXARM_REPO=https://github.com/agilexrobotics/pyAgxArm.git
ARG PYAGXARM_COMMIT=d90e234ba8e408cfa964b38aa9120b3131fc9f85
COPY docker/requirements.txt /tmp/requirements.txt
RUN python3 -m pip install --no-cache-dir -r /tmp/requirements.txt \
    && python3 -m pip install --no-cache-dir "git+${PYAGXARM_REPO}@${PYAGXARM_COMMIT}" \
    && python3 -c "import pyAgxArm, can; print('pyAgxArm OK, python-can', can.__version__)"

# ---------------------------------------------------------------------------
# 5. 容器內設定：supervisord、shell 環境
# ---------------------------------------------------------------------------
COPY docker/supervisord.conf /etc/supervisor/supervisord.conf
COPY docker/fluxbox/ /root/.fluxbox/
COPY docker/ros_env.sh /etc/profile.d/99-piper-ros.sh
RUN echo 'source /etc/profile.d/99-piper-ros.sh' >> /root/.bashrc \
    && mkdir -p /var/log/supervisor

ENV DISPLAY=:1 \
    VNC_GEOMETRY=1600x900 \
    NOVNC_PORT=6080 \
    RCUTILS_COLORIZED_OUTPUT=1

WORKDIR /ws
EXPOSE 6080
CMD ["/usr/bin/supervisord", "-n", "-c", "/etc/supervisor/supervisord.conf"]
