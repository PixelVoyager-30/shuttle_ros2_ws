#!/bin/bash
# ROS 2 Foxy 统一环境变量（全仓库每台穿梭车保持同一 ROS_DOMAIN_ID）

SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
export SHUTTLE_PROJECT_DIR="$( cd "$SCRIPT_DIR/.." && pwd )"
export SHUTTLE_ROS2_WS="${SHUTTLE_ROS2_WS:-${SHUTTLE_PROJECT_DIR}/ros2_ws}"
export SHUTTLE_WORK_DIR="${SHUTTLE_WORK_DIR:-${SHUTTLE_PROJECT_DIR}/runtime}"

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
    echo "[env.sh] 错误: 未找到 ${SHUTTLE_ROS2_WS}/install/setup.bash，请先在 ${SHUTTLE_ROS2_WS} 执行 colcon build" >&2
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

# 外部避障相机服务目录解析（优先环境变量 -> 其次工作目录下 ov_v* -> 最后兼容 /home/linux/linux_shuttle/ov_v*）
# 当前默认对齐测试车双相机环境（ov_v=右避障 14966, ov_v_1=后避障 14967）；
# 后续切回四相机现场车时，将 ENABLE_OV_V_2/ENABLE_OV_V_3 设为 true 并恢复四相机端口配置。
_resolve_ov_dir() {
    local sub="$1"
    if [ -d "${SHUTTLE_WORK_DIR}/${sub}" ]; then
        echo "${SHUTTLE_WORK_DIR}/${sub}"
    elif [ -d "${SHUTTLE_PROJECT_DIR}/${sub}" ]; then
        echo "${SHUTTLE_PROJECT_DIR}/${sub}"
    else
        echo "/home/linux/linux_shuttle/${sub}"
    fi
}

export OV_V_DIR="${OV_V_DIR:-$(_resolve_ov_dir ov_v)}"
export OV_V_1_DIR="${OV_V_1_DIR:-$(_resolve_ov_dir ov_v_1)}"
export OV_V_2_DIR="${OV_V_2_DIR:-$(_resolve_ov_dir ov_v_2)}"
export OV_V_3_DIR="${OV_V_3_DIR:-$(_resolve_ov_dir ov_v_3)}"
export ENABLE_OV_V_2="${ENABLE_OV_V_2:-false}"
export ENABLE_OV_V_3="${ENABLE_OV_V_3:-false}"
# ArmEntry 是避障 UDP 通信前置条件；纯软件无相机联调可传 enable_core:=false 或设 REQUIRE_OV_READY=false
export REQUIRE_OV_READY="${REQUIRE_OV_READY:-true}"
