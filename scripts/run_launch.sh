#!/bin/bash
# 前台运行入口（供 systemd Type=simple 或终端前台调试调用）
# 用法: ./run_launch.sh [透传给 ros2 launch 的额外参数，例如 enable_core:=false default_layer:=1]

set -e

SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/env.sh"

mkdir -p "${SHUTTLE_WORK_DIR}/logs"

start_ov_instance() {
    local name="$1"
    local dir="$2"
    local script="${dir}/run_dis_start.sh"
    local log_file="${SHUTTLE_WORK_DIR}/logs/${name}.log"
    if [ ! -f "$script" ]; then
        echo "[run_launch] 跳过 ${name} (${script} 不存在)"
        return 0
    fi
    # 若该实例已有 SynConfig 或 ArmEntry 在运行则不重复拉起
    local running=""
    for proc in SynConfig ArmEntry; do
        for pid in $(pgrep -x "$proc" 2>/dev/null || true); do
            if [ "$(readlink -f "/proc/${pid}/cwd" 2>/dev/null)" = "${dir}/bin" ]; then
                running="$pid"
                break 2
            fi
        done
    done
    if [ -n "$running" ]; then
        echo "[run_launch] ${name} 已在运行 (PID: ${running})"
    else
        echo "[run_launch] 启动 ${name} ..."
        nohup bash "$script" >> "$log_file" 2>&1 &
        sleep 1
    fi
}

# 清理残留 5000 端口占用（防止异常退出后重绑失败）
PORT_5000_PID=$(lsof -t -i:5000 2>/dev/null || true)
if [ -n "$PORT_5000_PID" ]; then
    echo "[run_launch] 清理占用 5000 端口的残留进程 (PID: ${PORT_5000_PID})"
    kill -9 $PORT_5000_PID 2>/dev/null || true
    sleep 1
fi

# 按需拉起外部四向避障服务（若传入 enable_core:=false 则跳过避障进程）
SKIP_OV=false
for arg in "$@"; do
    if [ "$arg" = "enable_core:=false" ]; then
        SKIP_OV=true
    fi
done

if [ "$SKIP_OV" = false ]; then
    start_ov_instance "ov_v"   "${OV_V_DIR}"
    start_ov_instance "ov_v_1" "${OV_V_1_DIR}"
    [ "${ENABLE_OV_V_2}" = "true" ] && start_ov_instance "ov_v_2" "${OV_V_2_DIR}"
    [ "${ENABLE_OV_V_3}" = "true" ] && start_ov_instance "ov_v_3" "${OV_V_3_DIR}"
fi

echo "[run_launch] ROS_DOMAIN_ID=${ROS_DOMAIN_ID}, RMW=${RMW_IMPLEMENTATION:-default}, WORK_DIR=${SHUTTLE_WORK_DIR}"
cd "${SHUTTLE_WORK_DIR}"
exec ros2 launch shuttle_fleet shuttle.launch.py "work_dir:=${SHUTTLE_WORK_DIR}" "$@"
