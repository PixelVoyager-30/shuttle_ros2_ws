# Linux Shuttle ROS 2 工作空间 (RK3588 / Ubuntu 20.04 / ROS 2 Foxy)

独立 ROS 2 工作空间，采用 **C++ 分进程解耦架构** 实现同层穿梭车互订与热力图双色轨迹展示：

- `src/shuttle_msgs` (`ament_cmake`)：自定义消息 `shuttle_msgs/msg/ShuttleState.msg`
- `src/shuttle_core` (`ament_cmake`, C/C++17)：底盘主控 `linux_shuttle` 与参数库 `libparam_set.so`，同时支持 **PES 调度** 与 **本地 CSV 表单任务**（`sku_data.csv` / `task_data.csv` / 8 列 `position_data.csv`），并向本机 UDP `5002` 非阻塞上报任务来源（PES / 车端自主）与实时状态
- `src/shuttle_fleet` (`ament_cmake`, C++17 `rclcpp`)：
  - `fleet_node`：接收本车 UDP `5002` → 按楼层 `cur_z` 动态发布/互订 `/shuttle/layer_<z>/state` → 暴露 `127.0.0.1:5001/fleet_state`
  - `mock_shuttle_node`：开发联调用虚拟车仿真节点（正式实车不启动）
  - `web/`：`py-app.py`（含 `/fleet_state` 代理、6/7/8 列热力图解析）与前端（`heatmap.js` 叠加同层多车位置/状态/电量及 PES 蓝线 / 车端橙线双色轨迹）
  - `launch/shuttle.launch.py`：一键拉起 `linux_shuttle`、`fleet_node` 与 Web 网关
- 运行数据目录默认即工作空间根目录本身（`config/config.json`、`config/rssi.conf`、`config/local_task.conf`、`position_data.csv`、`sku_data.csv`、`task_data.csv`、`logs/`），可通过环境变量 `SHUTTLE_WORK_DIR` 覆盖。

---

## 1. 在 RK3588 (Ubuntu 20.04 + ROS 2 Foxy) 上编译

安装编译工具与 CycloneDDS（工业 Wi-Fi 下比默认 Fast RTPS 更稳；若未装过旧工程依赖，同步补齐 MySQL/SNMP/FreeType 开发库）：

```bash
sudo apt update
sudo apt install -y python3-colcon-common-extensions ros-foxy-rmw-cyclonedds-cpp
# 首次在新系统编译 shuttle_core 时需确保已安装：
# sudo apt install -y libmysqlclient-dev libsnmp-dev libfreetype6-dev
```

在 `ros2_ws` 根目录执行编译：

```bash
source /opt/ros/foxy/setup.bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
chmod +x scripts/*.sh
```

> 修改 `src/shuttle_fleet/web/` 下前端或 Python 后，需重新执行 `colcon build --packages-select shuttle_fleet`（或编译时加 `--symlink-install`）。

验证消息定义：

```bash
source install/setup.bash
ros2 interface show shuttle_msgs/msg/ShuttleState
```

---

## 2. 单机无硬件快速联调（同层互订 / 异层屏蔽 / 双色轨迹 / 动态换层）

以下各终端均在 `ros2_ws` 根目录执行：

```bash
# 终端 1：启动 fleet_node + Web（关闭真车 linux_shuttle）
source scripts/env.sh
ros2 launch shuttle_fleet shuttle.launch.py enable_core:=false default_layer:=1

# 终端 2：模拟本车 #3（经 UDP 5002 替代 linux_shuttle，1 层 PES 蓝色轨迹）
source scripts/env.sh
ros2 run shuttle_fleet mock_shuttle_node --ros-args -r __node:=mock_self \
  -p board_id:=3 -p layer:=1 -p start_x:=1 -p start_y:=1 -p end_x:=1 -p end_y:=8 \
  -p task_source:=1 -p battery_pct:=88 -p feed_local_udp:=true

# 终端 3：模拟同层他车 #101（1 层，车端自主橙色轨迹）
source scripts/env.sh
ros2 run shuttle_fleet mock_shuttle_node --ros-args -r __node:=mock_101 \
  -p board_id:=101 -p layer:=1 -p start_x:=3 -p start_y:=2 -p end_x:=3 -p end_y:=7 \
  -p task_source:=2 -p battery_pct:=64

# 终端 4：模拟异层他车 #102（2 层，应被 1 层本车屏蔽）
source scripts/env.sh
ros2 run shuttle_fleet mock_shuttle_node --ros-args -r __node:=mock_102 \
  -p board_id:=102 -p layer:=2 -p start_x:=2 -p start_y:=1 -p end_x:=2 -p end_y:=6 \
  -p task_source:=1 -p battery_pct:=92
```

访问 `http://<工控机IP>:8000` → 切到 **热力地图** 标签页，可看到 1 层的本车 `#3`（蓝线）与他车 `#101`（橙线），2 层的 `#102` 被屏蔽。

测试动态换层（需先 `source scripts/env.sh` 保持同一 `ROS_DOMAIN_ID`）：

```bash
source scripts/env.sh
ros2 param set /mock_self layer 2
```

网页会自动切换到第 2 层，转为显示 `#102` 并屏蔽 `#101`。

---

## 3. 实车启动与运维

### 手工启停与巡检（在 `ros2_ws` 根目录执行）

```bash
./scripts/start_ros2.sh      # 后台启动（含 ov_v、linux_shuttle、fleet_node、Web）
./scripts/status_ros2.sh     # 查看进程状态与本机 127.0.0.1:5001/fleet_state
./scripts/stop_ros2.sh       # 优雅停止全部服务与避障进程
```

### systemd 开机自启

先按实际部署路径核对 `deploy/systemd/linux-shuttle-ros2.service` 中的 `WorkingDirectory` / `ExecStart` / `ExecStopPost`，然后启用：

```bash
sudo systemctl disable --now linux-shuttle.service 2>/dev/null || true
sudo cp deploy/systemd/linux-shuttle-ros2.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now linux-shuttle-ros2.service
sudo journalctl -u linux-shuttle-ros2 -f
```

---

## 4. 多机 Wi-Fi 排错与现场部署分离

1. 确保每台车 `config/config.json` 中的 **`board_id`** 唯一，且 `scripts/env.sh` 中的 **`ROS_DOMAIN_ID`** 全库一致（默认 `42`）。
2. 若多车在同一 Wi-Fi 下互不可见：
   - 从编译产物复制模板：`cp install/shuttle_fleet/share/shuttle_fleet/config/cyclonedds.xml config/cyclonedds.xml`；
   - 将 `<NetworkInterfaceAddress>` 绑定为车队 Wi-Fi 网卡名（如 `wlan0`）；
   - 如工业 AP 禁用 UDP 组播，将 `<AllowMulticast>` 改为 `false`，并取消 `<Peers>` 注释填入所有穿梭车 IP。
3. 现场“源码与部署分离”：编译完成后仅保留 `install/`、`scripts/`、`deploy/`、`config/`（含 `config.json`、`rssi.conf`、`local_task.conf`）、`position_data.csv` 和 `logs/`，可安全移除 `src/` 与 `build/`。

---

## 5. PES 与本地表单双任务兼容及离线回归测试

详细改造设计见 [`docs/本地表单任务兼容改造设计方案.md`](docs/本地表单任务兼容改造设计方案.md)。

- **双通道并行（无互斥开关）**：程序启动后 PES 协议监听与本地表单线程同时运行；无 `sku_data.csv` 或无待执行任务行时，本地线程保持静默零干扰。
- **本地任务配置 (`config/local_task.conf`)**：默认 `execute_enable=1`、`handover_points=1/1/1`（支持逗号分隔多层交接点）、`db_sync_write_enable=1`；非货位/禁放点统一由数据库 `gb_resource_position.location=0` 控制，无需手配 `3/1/1`。
- **数据库与 RSSI 解耦 (`config/rssi.conf`)**：`db_*` 与 `snmp_*` 独立校验；`point_query` 读取 7 列（含 `barcode` 与 `location`），兼容 PES 任务预约态 `state=1`（入库不选、载货绕行、本地不改写）并自动裁剪 `barcode` 首尾空格；本地任务取/放货完成后回写 `state`（`0`/`2`）与 `barcode`；`position_data.csv` 统一落盘 8 列（兼容旧 5/6/7 列输入），热力图同步兼容 6/7/8 列。
- **本地任务异常处理**：遇车辆故障、货位阻塞或转弯板扫码冲突时，本地任务立即将 `task_data.csv` 与 `sku_data.csv` 标为 `失败` 并停止后续队列，需人工清错与核对 CSV 后重新下发（已移除网页任务异常恢复功能）。
- **离线回归自测（无需硬件 / MySQL / ROS 2）**：

```bash
python3 test/unit/run_local_compat_tests.py
```
