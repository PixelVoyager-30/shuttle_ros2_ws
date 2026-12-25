#!/bin/bash
# 前台运行入口（供 systemd Type=simple 或终端前台调试调用）
# 用法: ./run_launch.sh [透传给 ros2 launch 的额外参数，例如 enable_core:=false default_layer:=1]

set -e

SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/env.sh"

mkdir -p "${SHUTTLE_WORK_DIR}/config" "${SHUTTLE_WORK_DIR}/logs"

# 首次启动自动按需初始化运行目录（只补缺失文件，绝不覆盖现场已有标定与货位数据）
init_runtime_dir() {
    local tpl_dir="${SHUTTLE_ROS2_WS}/install/shuttle_core/share/shuttle_core/config"
    if [ ! -d "${tpl_dir}" ]; then
        tpl_dir="${SHUTTLE_ROS2_WS}/src/shuttle_core/config"
    fi
    if [ ! -d "${tpl_dir}" ]; then
        echo "[run_launch] 警告: 未找到默认配置模板目录 (${tpl_dir})" >&2
        return 0
    fi

    local cfg_file
    for cfg_file in config.json local_task.conf rssi.conf; do
        if [ ! -f "${SHUTTLE_WORK_DIR}/config/${cfg_file}" ] && [ -f "${tpl_dir}/${cfg_file}" ]; then
            cp "${tpl_dir}/${cfg_file}" "${SHUTTLE_WORK_DIR}/config/${cfg_file}"
            echo "[run_launch] 已初始化默认配置: ${SHUTTLE_WORK_DIR}/config/${cfg_file}"
        fi
    done

    if [ ! -f "${SHUTTLE_WORK_DIR}/position_data.csv" ] && [ -f "${tpl_dir}/position_data.csv" ]; then
        cp "${tpl_dir}/position_data.csv" "${SHUTTLE_WORK_DIR}/position_data.csv"
        echo "[run_launch] 已初始化默认点位表: ${SHUTTLE_WORK_DIR}/position_data.csv"
    fi

    if [ ! -f "${SHUTTLE_WORK_DIR}/sku_data.csv" ]; then
        if [ -f "${tpl_dir}/sku_data.csv" ]; then
            cp "${tpl_dir}/sku_data.csv" "${SHUTTLE_WORK_DIR}/sku_data.csv"
        elif [ -f "${SHUTTLE_ROS2_WS}/src/shuttle_core/config/sku_data.csv" ]; then
            cp "${SHUTTLE_ROS2_WS}/src/shuttle_core/config/sku_data.csv" "${SHUTTLE_WORK_DIR}/sku_data.csv"
        else
            printf '%s\n' 'pallet_id,cargo_type,start_point,current_segment,status,target_point,task_id,error_code' > "${SHUTTLE_WORK_DIR}/sku_data.csv"
        fi
        echo "[run_launch] 已初始化空任务表(仅表头): ${SHUTTLE_WORK_DIR}/sku_data.csv"
    fi
}

init_runtime_dir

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

start_ov_instance() {
    local name="$1"
    local dir="$2"
    local script="${dir}/run_dis_start.sh"
    local log_file="${SHUTTLE_WORK_DIR}/logs/${name}.log"
    if [ ! -f "$script" ]; then
        echo "[run_launch] 警告: ${name} 未找到启动脚本 (${script})"
        return 1
    fi

    local syn_pid arm_pid
    syn_pid=$(find_ov_process SynConfig "$dir" || true)
    arm_pid=$(find_ov_process ArmEntry "$dir" || true)
    if [ -n "$arm_pid" ]; then
        echo "[run_launch] ${name} 已在运行 (ArmEntry=${arm_pid}${syn_pid:+, SynConfig=${syn_pid}})"
        return 0
    fi

    echo "[run_launch] 启动 ${name} (${script}) ..."
    nohup bash "$script" >> "$log_file" 2>&1 &

    # 轮询等待 ArmEntry 就绪（最多 3 秒），对齐 shuttle-本地任务/scripts/start.sh 校验逻辑
    for _ in 1 2 3 4 5 6; do
        sleep 0.5
        arm_pid=$(find_ov_process ArmEntry "$dir" || true)
        [ -n "$arm_pid" ] && break
    done
    syn_pid=$(find_ov_process SynConfig "$dir" || true)

    if [ -n "$arm_pid" ]; then
        echo "[run_launch] ${name} 启动成功 (ArmEntry=${arm_pid}${syn_pid:+, SynConfig=${syn_pid}})"
        return 0
    fi

    if [ -n "$syn_pid" ]; then
        echo "[run_launch] 错误: ${name} SynConfig 已启动 (PID: ${syn_pid})，但 ArmEntry 未就绪" >&2
    else
        echo "[run_launch] 错误: ${name} 启动失败（ArmEntry 未运行，日志: ${log_file}）" >&2
    fi
    return 1
}

# 清理残留 5000 端口占用（防止异常退出后重绑失败）
PORT_5000_PID=$(lsof -t -i:5000 2>/dev/null || true)
if [ -n "$PORT_5000_PID" ]; then
    echo "[run_launch] 清理占用 5000 端口的残留进程 (PID: ${PORT_5000_PID})"
    kill -9 $PORT_5000_PID 2>/dev/null || true
    sleep 1
fi

# 按需拉起外部避障服务（默认启用后向 ov_v_1=14982 与右向 ov_v_3=14984；传入 enable_core:=false 则跳过避障进程）
SKIP_OV=false
for arg in "$@"; do
    if [ "$arg" = "enable_core:=false" ]; then
        SKIP_OV=true
    fi
done

if [ "$SKIP_OV" = false ]; then
    OV_FAILED=0
    if [ "${ENABLE_OV_V}" = "true" ]; then
        start_ov_instance "ov_v" "${OV_V_DIR}" || OV_FAILED=1
    fi
    if [ "${ENABLE_OV_V_1}" = "true" ]; then
        start_ov_instance "ov_v_1" "${OV_V_1_DIR}" || OV_FAILED=1
    fi
    if [ "${ENABLE_OV_V_2}" = "true" ]; then
        start_ov_instance "ov_v_2" "${OV_V_2_DIR}" || OV_FAILED=1
    fi
    if [ "${ENABLE_OV_V_3}" = "true" ]; then
        start_ov_instance "ov_v_3" "${OV_V_3_DIR}" || OV_FAILED=1
    fi

    if [ "${OV_FAILED}" -ne 0 ]; then
        if [ "${REQUIRE_OV_READY}" = "true" ]; then
            echo "[run_launch] 错误: 避障服务未全部就绪，停止本次启动（纯软件联调可设 REQUIRE_OV_READY=false 或传 enable_core:=false）" >&2
            if [ "${ENABLE_OV_V}" = "true" ]; then echo "  ov_v 目录:   ${OV_V_DIR}" >&2; fi
            if [ "${ENABLE_OV_V_1}" = "true" ]; then echo "  ov_v_1 目录: ${OV_V_1_DIR}" >&2; fi
            if [ "${ENABLE_OV_V_2}" = "true" ]; then echo "  ov_v_2 目录: ${OV_V_2_DIR}" >&2; fi
            if [ "${ENABLE_OV_V_3}" = "true" ]; then echo "  ov_v_3 目录: ${OV_V_3_DIR}" >&2; fi
            bash "${SCRIPT_DIR}/stop_ros2.sh" --ov-only || true
            exit 1
        else
            echo "[run_launch] 警告: 部分避障服务未就绪，已按 REQUIRE_OV_READY=${REQUIRE_OV_READY} 继续启动" >&2
        fi
    fi
fi

echo "[run_launch] ROS_DOMAIN_ID=${ROS_DOMAIN_ID}, RMW=${RMW_IMPLEMENTATION:-default}, WORK_DIR=${SHUTTLE_WORK_DIR}"
cd "${SHUTTLE_WORK_DIR}"
exec ros2 launch shuttle_fleet shuttle.launch.py "work_dir:=${SHUTTLE_WORK_DIR}" "$@"
