#!/bin/bash
# ROS 2 版状态巡检脚本：查看进程状态、避障进程及本机同层车队同步状态

SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
SHUTTLE_ROS2_WS="$( cd "$SCRIPT_DIR/.." && pwd )"
SHUTTLE_WORK_DIR="${SHUTTLE_WORK_DIR:-${SHUTTLE_ROS2_WS}}"

OV_V_DIR="${OV_V_DIR:-/home/linux/linux_shuttle/ov_v}"
OV_V_1_DIR="${OV_V_1_DIR:-/home/linux/linux_shuttle/ov_v_1}"
OV_V_2_DIR="${OV_V_2_DIR:-/home/linux/linux_shuttle/ov_v_2}"
OV_V_3_DIR="${OV_V_3_DIR:-/home/linux/linux_shuttle/ov_v_3}"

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

check_ov() {
    local label="$1"
    local dir="$2"
    local found=""
    for proc in SynConfig ArmEntry; do
        for pid in $(pgrep -x "$proc" 2>/dev/null || true); do
            if [ "$(readlink -f "/proc/${pid}/cwd" 2>/dev/null)" = "${dir}/bin" ]; then
                found="${proc}:${pid}"
                break 2
            fi
        done
    done
    if [ -n "$found" ]; then
        printf "%-16s ✓ 运行中 (%s)\n" "$label" "$found"
    else
        printf "%-16s ✗ 未运行\n" "$label"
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
check_ov   "ov_v_2:"        "${OV_V_2_DIR}"
check_ov   "ov_v_3:"        "${OV_V_3_DIR}"

echo ""
echo "---------- 本机 ROS 2 车队接口 (127.0.0.1:5001/fleet_state) ----------"
if command -v curl >/dev/null 2>&1; then
    curl -s --max-time 1 http://127.0.0.1:5001/fleet_state || echo "接口不可达 (fleet_node 未启动)"
    echo ""
else
    echo "未安装 curl，跳过接口探测"
fi

echo ""
echo "日志目录: ${SHUTTLE_WORK_DIR}/logs"
echo "  tail -f ${SHUTTLE_WORK_DIR}/logs/ros2_launch.log"
echo "  tail -f ${SHUTTLE_WORK_DIR}/logs/linux_shuttle.log"
echo "  tail -f ${SHUTTLE_WORK_DIR}/logs/web_service.log"
