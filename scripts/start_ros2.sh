#!/bin/bash
# 手工后台启动脚本（SSH 断开后继续运行，替代原 scripts/start.sh）
# 用法: ./start_ros2.sh [额外 launch 参数，如 enable_core:=false default_layer:=1]

set -e

SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/env.sh"

mkdir -p "${SHUTTLE_WORK_DIR}/logs"
PID_FILE="${SHUTTLE_WORK_DIR}/.ros2_launch.pid"
LAUNCH_LOG="${SHUTTLE_WORK_DIR}/logs/ros2_launch.log"

echo "=========================================="
echo "     Linux Shuttle ROS 2 后台启动"
echo "=========================================="
echo "项目目录: ${SHUTTLE_PROJECT_DIR}"
echo "工作空间: ${SHUTTLE_ROS2_WS}"
echo "运行目录: ${SHUTTLE_WORK_DIR}"
echo "DomainID: ${ROS_DOMAIN_ID}"
echo ""

# 如已有旧服务在运行，先优雅停止
if [ -f "${PID_FILE}" ] || pgrep -f "shuttle_fleet.*shuttle\.launch\.py" >/dev/null 2>&1 || pgrep -f "shuttle_core/linux_shuttle" >/dev/null 2>&1; then
    echo "检测到已有服务运行，先执行 stop_ros2.sh ..."
    bash "${SCRIPT_DIR}/stop_ros2.sh"
    sleep 1
fi

# 使用 setsid 独立进程组后台运行，便于 stop_ros2.sh 向整个进程组发送 SIGINT 优雅关闭
nohup setsid bash "${SCRIPT_DIR}/run_launch.sh" "$@" >> "${LAUNCH_LOG}" 2>&1 < /dev/null &
LAUNCH_PGID=$!
echo "${LAUNCH_PGID}" > "${PID_FILE}"

# 观察启动状态（覆盖双相机 ArmEntry 校验耗时，若中途异常退出立即报错）
for _ in 1 2 3 4 5; do
    sleep 1
    if ! kill -0 "${LAUNCH_PGID}" 2>/dev/null; then
        echo "错误: ros2 launch 或避障相机启动失败，请查看日志: tail -n 50 ${LAUNCH_LOG}"
        rm -f "${PID_FILE}"
        exit 1
    fi
done

echo "启动成功 (Launch PGID: ${LAUNCH_PGID})"
echo "日志文件: ${LAUNCH_LOG}"
echo "查看状态: ${SCRIPT_DIR}/status_ros2.sh"
echo "停止服务: ${SCRIPT_DIR}/stop_ros2.sh"
