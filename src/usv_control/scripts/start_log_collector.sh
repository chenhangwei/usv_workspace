#!/usr/bin/env bash
# 手动启动单机 v21 异构 2D/3D 导航日志收集器
set -e
NS="${1:-usv_01}"
VTYPE="${2:-usv_diff}"
source /opt/ros/jazzy/setup.bash
source "${HOME}/usv_workspace/install/setup.bash"
exec ros2 run usv_control log_collector --ros-args -r __ns:="/${NS}" -p vehicle_type:="${VTYPE}"
