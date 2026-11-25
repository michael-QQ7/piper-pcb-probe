# PiPER 工作空間環境（login shell 與互動 shell 共用）
# shellcheck disable=SC1091
if [ -f /opt/ros/humble/setup.bash ]; then
  . /opt/ros/humble/setup.bash
fi
if [ -f /ws/install/setup.bash ]; then
  . /ws/install/setup.bash
fi
export LC_NUMERIC=en_US.UTF-8
export DISPLAY="${DISPLAY:-:1}"
