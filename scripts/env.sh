#!/bin/bash
# ROS 2 Foxy 统一环境变量（全仓库每台穿梭车保持同一 ROS_DOMAIN_ID）

SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
export SHUTTLE_ROS2_WS="$( cd "$SCRIPT_DIR/.." && pwd )"
export SHUTTLE_WORK_DIR="${SHUTTLE_WORK_DIR:-${SHUTTLE_ROS2_WS}}"

# ROS 2 发行版与全库统一 Domain ID（切勿按楼层拆分 Domain ID，同层隔离由 /shuttle/layer_<z>/state 实现）
export ROS_DISTRO="${ROS_DISTRO:-foxy}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export ROS_LOCALHOST_ONLY=0

# 加载 ROS 2 Foxy 与本工作空间环境
if [ -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]; then
    # shellcheck disable=SC1090
    source "/opt/ros/${ROS_DISTRO}/setup.bash"
else
    echo "[env.sh] 错误: 未找到 /opt/ros/${ROS_DISTRO}/setup.bash" >&2
    return 1 2>/dev/null || exit 1
fi

if [ -f "${SHUTTLE_ROS2_WS}/install/setup.bash" ]; then
    # shellcheck disable=SC1090
    source "${SHUTTLE_ROS2_WS}/install/setup.bash"
else
    echo "[env.sh] 错误: 未找到 ${SHUTTLE_ROS2_WS}/install/setup.bash，请先执行 colcon build" >&2
    return 1 2>/dev/null || exit 1
fi

# RMW 选择：若已安装 CycloneDDS 则优先使用（工业 Wi-Fi 下更稳），否则沿用 Foxy 默认 Fast RTPS
if [ -z "${RMW_IMPLEMENTATION:-}" ]; then
    if [ -f "/opt/ros/${ROS_DISTRO}/lib/librmw_cyclonedds_cpp.so" ]; then
        export RMW_IMPLEMENTATION="rmw_cyclonedds_cpp"
    fi
fi

if [ "${RMW_IMPLEMENTATION:-}" = "rmw_cyclonedds_cpp" ] && [ -z "${CYCLONEDDS_URI:-}" ]; then
    CYCLONE_CFG="${SHUTTLE_WORK_DIR}/config/cyclonedds.xml"
    if [ ! -f "${CYCLONE_CFG}" ]; then
        CYCLONE_CFG="${SHUTTLE_ROS2_WS}/install/shuttle_fleet/share/shuttle_fleet/config/cyclonedds.xml"
    fi
    if [ -f "${CYCLONE_CFG}" ]; then
        export CYCLONEDDS_URI="file://${CYCLONE_CFG}"
    fi
fi

# 外部四向避障服务目录开关（与原 start.sh 保持一致）
export OV_V_DIR="${OV_V_DIR:-/home/linux/linux_shuttle/ov_v}"
export OV_V_1_DIR="${OV_V_1_DIR:-/home/linux/linux_shuttle/ov_v_1}"
export OV_V_2_DIR="${OV_V_2_DIR:-/home/linux/linux_shuttle/ov_v_2}"
export OV_V_3_DIR="${OV_V_3_DIR:-/home/linux/linux_shuttle/ov_v_3}"
export ENABLE_OV_V_2="${ENABLE_OV_V_2:-true}"
export ENABLE_OV_V_3="${ENABLE_OV_V_3:-true}"
