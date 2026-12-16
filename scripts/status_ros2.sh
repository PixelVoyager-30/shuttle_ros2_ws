#!/bin/bash
# ROS 2 版状态巡检脚本：查看进程状态、避障进程及本机同层车队同步状态

SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
SHUTTLE_PROJECT_DIR="$( cd "$SCRIPT_DIR/.." && pwd )"
SHUTTLE_ROS2_WS="${SHUTTLE_ROS2_WS:-${SHUTTLE_PROJECT_DIR}/ros2_ws}"
SHUTTLE_WORK_DIR="${SHUTTLE_WORK_DIR:-${SHUTTLE_PROJECT_DIR}/runtime}"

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

OV_V_DIR="${OV_V_DIR:-$(_resolve_ov_dir ov_v)}"
OV_V_1_DIR="${OV_V_1_DIR:-$(_resolve_ov_dir ov_v_1)}"
OV_V_2_DIR="${OV_V_2_DIR:-$(_resolve_ov_dir ov_v_2)}"
OV_V_3_DIR="${OV_V_3_DIR:-$(_resolve_ov_dir ov_v_3)}"
ENABLE_OV_V_2="${ENABLE_OV_V_2:-false}"
ENABLE_OV_V_3="${ENABLE_OV_V_3:-false}"

check_proc() {
    local label="$1"
    local pattern="$2"
    local pid
    pid=$(pgrep -f "$pattern" 2>/dev/null | head -1 || true)
    if [ -n "$pid" ]; then
        printf "%-16s ✓ 运行中 (PID: %s)\n" "$label" "$pid"
    else
        printf "%-16s ✗ 未运行\n" "$label"
    fi
}

find_ov_process() {
    local proc_name="$1"
    local dir="$2"
    local target_bin pid
    target_bin=$(readlink -f "${dir}/bin" 2>/dev/null || echo "${dir%/}/bin")
    for pid in $(pgrep -x "$proc_name" 2>/dev/null || true); do
        if [ "$(readlink -f "/proc/${pid}/cwd" 2>/dev/null || true)" = "${target_bin}" ]; then
            echo "$pid"
            return 0
        fi
    done
    return 1
}

check_ov() {
    local label="$1"
    local dir="$2"
    local syn_pid arm_pid
    syn_pid=$(find_ov_process SynConfig "$dir" || true)
    arm_pid=$(find_ov_process ArmEntry "$dir" || true)
    if [ -n "$arm_pid" ]; then
        printf "%-16s ✓ 运行中 (ArmEntry=%s%s)\n" "$label" "$arm_pid" "${syn_pid:+, SynConfig=${syn_pid}}"
    else
        printf "%-16s ✗ 未就绪 (目录: %s)\n" "$label" "$dir"
    fi
}

echo "=========================================="
echo "    Linux Shuttle ROS 2 运行状态"
echo "=========================================="
check_proc "ros2 launch:"   "shuttle_fleet.*shuttle\.launch\.py"
check_proc "linux_shuttle:" "shuttle_core/linux_shuttle"
check_proc "fleet_node:"    "shuttle_fleet/fleet_node"
check_proc "Web 服务:"      "python3.*py-app\.py"
check_ov   "ov_v:"          "${OV_V_DIR}"
check_ov   "ov_v_1:"        "${OV_V_1_DIR}"
[ "${ENABLE_OV_V_2}" = "true" ] && check_ov "ov_v_2:" "${OV_V_2_DIR}"
[ "${ENABLE_OV_V_3}" = "true" ] && check_ov "ov_v_3:" "${OV_V_3_DIR}"

echo ""
echo "---------- 本机 ROS 2 车队接口 (127.0.0.1:5001/fleet_state) ----------"
if command -v curl >/dev/null 2>&1; then
    curl -s --max-time 1 http://127.0.0.1:5001/fleet_state || echo "接口不可达 (fleet_node 未启动)"
    echo ""
else
    echo "未安装 curl，跳过接口探测"
fi

echo ""
echo "运行目录: ${SHUTTLE_WORK_DIR}"
echo "日志目录: ${SHUTTLE_WORK_DIR}/logs"
echo "  tail -f ${SHUTTLE_WORK_DIR}/logs/ros2_launch.log"
echo "  tail -f ${SHUTTLE_WORK_DIR}/logs/linux_shuttle.log"
echo "  tail -f ${SHUTTLE_WORK_DIR}/logs/web_service.log"
