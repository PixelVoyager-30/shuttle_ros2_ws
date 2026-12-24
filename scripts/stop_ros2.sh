#!/bin/bash
# ROS 2 版停止脚本：优雅停止 ros2 launch 进程组（含 linux_shuttle / fleet_node / py-app.py）及 ov_v 服务
# 用法: ./stop_ros2.sh [--ov-only]

SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
SHUTTLE_PROJECT_DIR="$( cd "$SCRIPT_DIR/.." && pwd )"
SHUTTLE_ROS2_WS="${SHUTTLE_ROS2_WS:-${SHUTTLE_PROJECT_DIR}/ros2_ws}"
SHUTTLE_WORK_DIR="${SHUTTLE_WORK_DIR:-${SHUTTLE_PROJECT_DIR}/runtime}"

OV_V_DIR="${OV_V_DIR:-/home/linux/linux_shuttle/ov_v}"
OV_V_1_DIR="${OV_V_1_DIR:-/home/linux/linux_shuttle/ov_v_1}"
OV_V_2_DIR="${OV_V_2_DIR:-/home/linux/linux_shuttle/ov_v_2}"
OV_V_3_DIR="${OV_V_3_DIR:-/home/linux/linux_shuttle/ov_v_3}"

PID_FILE="${SHUTTLE_WORK_DIR}/.ros2_launch.pid"
OV_ONLY=false
if [ "${1:-}" = "--ov-only" ]; then
    OV_ONLY=true
fi

stop_ov_instance() {
    local name="$1"
    local dir="$2"
    [ ! -d "$dir" ] && return 0
    local target_dir
    target_dir=$(readlink -f "${dir}" 2>/dev/null || echo "${dir%/}")
    # 仅在该目录确有运行中的 SynConfig / ArmEntry 时再调用停止脚本
    local has_proc=0
    local proc pid cwd
    for proc in SynConfig ArmEntry; do
        for pid in $(pgrep -x "$proc" 2>/dev/null || true); do
            cwd=$(readlink -f "/proc/${pid}/cwd" 2>/dev/null || true)
            if [ "$cwd" = "${target_dir}" ] || [ "$cwd" = "${target_dir}/bin" ]; then
                has_proc=1
                break 2
            fi
        done
    done
    [ "$has_proc" -eq 0 ] && return 0

    if [ -f "${dir}/run_dis_stop.sh" ]; then
        echo "调用 ${name}/run_dis_stop.sh ..."
        bash "${dir}/run_dis_stop.sh" 2>/dev/null || true
    fi
    for proc in SynConfig ArmEntry; do
        for pid in $(pgrep -x "$proc" 2>/dev/null || true); do
            local cwd
            cwd=$(readlink -f "/proc/${pid}/cwd" 2>/dev/null || true)
            if [ "$cwd" = "${target_dir}" ] || [ "$cwd" = "${target_dir}/bin" ]; then
                echo "停止 ${name} ${proc} (PID: ${pid})..."
                kill "$pid" 2>/dev/null || true
                sleep 1
                kill -0 "$pid" 2>/dev/null && kill -9 "$pid" 2>/dev/null || true
            fi
        done
    done
}

if [ "$OV_ONLY" = false ]; then
    echo "=========================================="
    echo "     Linux Shuttle ROS 2 停止脚本"
    echo "=========================================="

    # 1. 向 ros2 launch 进程组发 SIGINT（最优雅，让 launch 自动有序回收所有子节点）
    if [ -f "${PID_FILE}" ]; then
        PGID=$(cat "${PID_FILE}" 2>/dev/null || true)
        if [ -n "$PGID" ] && kill -0 "$PGID" 2>/dev/null; then
            echo "发送 SIGINT 给 ros2 launch 进程组 (PGID: ${PGID})..."
            kill -INT -- "-${PGID}" 2>/dev/null || kill -INT "$PGID" 2>/dev/null || true
            for _ in 1 2 3 4 5 6 7 8; do
                kill -0 "$PGID" 2>/dev/null || break
                sleep 0.5
            done
            if kill -0 "$PGID" 2>/dev/null; then
                echo "超时未退出，发送 SIGTERM..."
                kill -TERM -- "-${PGID}" 2>/dev/null || kill -TERM "$PGID" 2>/dev/null || true
                sleep 2
            fi
            if kill -0 "$PGID" 2>/dev/null; then
                echo "强制终止残留进程组..."
                kill -9 -- "-${PGID}" 2>/dev/null || kill -9 "$PGID" 2>/dev/null || true
            fi
        fi
        rm -f "${PID_FILE}"
    fi

    # 2. 兜底清理单独拉起或孤儿残留进程
    for pattern in "shuttle_fleet.*shuttle\.launch\.py" "shuttle_fleet/fleet_node" "shuttle_core/linux_shuttle" "python3.*py-app\.py"; do
        PIDS=$(pgrep -f "$pattern" 2>/dev/null || true)
        for pid in $PIDS; do
            [ "$pid" = "$$" ] && continue
            echo "停止残留进程 [${pattern}] (PID: ${pid})..."
            kill -INT "$pid" 2>/dev/null || true
            sleep 1
            kill -0 "$pid" 2>/dev/null && kill -9 "$pid" 2>/dev/null || true
        done
    done

    # 3. 兜底释放 5000 / 5001 端口
    for port in 5000 5001; do
        P_PID=$(lsof -t -i:"${port}" 2>/dev/null || true)
        if [ -n "$P_PID" ]; then
            echo "强制释放残留占用端口 ${port} (PID: ${P_PID})..."
            kill -9 $P_PID 2>/dev/null || true
        fi
    done
fi

# 4. 停止外部避障进程（遍历全部 4 个目录，安全清理任何仍在运行的 ov_v* 实例）
stop_ov_instance "ov_v"   "${OV_V_DIR}"
stop_ov_instance "ov_v_1" "${OV_V_1_DIR}"
stop_ov_instance "ov_v_2" "${OV_V_2_DIR}"
stop_ov_instance "ov_v_3" "${OV_V_3_DIR}"

echo "所有服务已停止"
