# Linux Shuttle ROS 2 穿梭车系统 (RK3588 / Ubuntu 20.04 / ROS 2 Foxy)

本仓库采用 **整机项目根 (`shuttle_ros2`) + 纯净 ROS 2 工作空间 (`ros2_ws`) + 独立运行目录 (`runtime`)** 的标准分层结构，基于 **C/C++ 分进程解耦架构** 实现纯本地 CSV 表单任务、同层穿梭车互订与热力图双色轨迹展示：

```text
shuttle_ros2/                        # 项目仓库根
├── README.md
├── docs/                            # 架构设计与代码走读文档
├── deploy/                          # systemd 开机自启配置
├── scripts/                         # 启停、环境加载与状态巡检脚本
├── runtime/                         # 默认现场可写运行目录（SHUTTLE_WORK_DIR，不入 Git）
│   ├── config/                      #   首次启动自动初始化：config.json / local_task.conf / rssi.conf
│   ├── position_data.csv            #   首次启动自动初始化的 8 列点位与货位表
│   ├── sku_data.csv                 #   首次启动自动初始化的空任务表（仅含表头，运行期另自动生成 task_data.csv）
│   └── logs/                        #   运行期日志（与 ros2_ws/log/ 编译日志彻底分离）
└── ros2_ws/                         # 纯净 ROS 2 工作空间（只含 src / build / install / log）
    └── src/
        ├── shuttle_msgs/            # 自定义消息 shuttle_msgs/msg/ShuttleState.msg
        ├── shuttle_core/            # 底盘主控 linux_shuttle、libparam_set.so 与唯一默认配置模板 config/
        └── shuttle_fleet/           # fleet_node、mock_shuttle_node、web/ 与 launch/shuttle.launch.py
```

- **`ros2_ws/src/shuttle_msgs`** (`ament_cmake`)：自定义消息 `shuttle_msgs/msg/ShuttleState.msg`
- **`ros2_ws/src/shuttle_core`** (`ament_cmake`, C/C++17)：底盘主控 `linux_shuttle` 与参数库 `libparam_set.so`，当前默认**纯本地 CSV 表单任务模式**（`sku_data.csv` / `task_data.csv` / 8 列 `position_data.csv`；PES TCP 与 MySQL 同步入口已注释保留，便于后续恢复兼容），并向本机 UDP `5002` 非阻塞上报任务来源与实时状态；`config/` 下保存全仓唯一默认配置与点位表模板
- **`ros2_ws/src/shuttle_fleet`** (`ament_cmake`, C++17 `rclcpp`)：
  - `fleet_node`：接收本车 UDP `5002` → 按楼层 `cur_z` 动态发布/互订 `/shuttle/layer_<z>/state` → 暴露 `127.0.0.1:5001/fleet_state`
  - `mock_shuttle_node`：开发联调用虚拟车仿真节点（正式实车不启动）
  - `web/`：`py-app.py`（含 `/fleet_state` 代理、6/7/8 列热力图解析）与前端（`heatmap.js` 叠加同层多车位置/状态/电量及 PES 蓝线 / 车端橙线双色轨迹）
  - `launch/shuttle.launch.py`：一键拉起 `linux_shuttle`、`fleet_node` 与 Web 网关
- **运行数据目录 (`SHUTTLE_WORK_DIR`)**：默认指向 `shuttle_ros2/runtime/`（可通过环境变量 `SHUTTLE_WORK_DIR` 指定到仓库外路径）。首次启动时脚本会自动从 `ros2_ws/install/shuttle_core/share/shuttle_core/config/` 补齐缺失的配置文件、初始 `position_data.csv` 与仅含表头的空 `sku_data.csv`，**已存在的现场文件绝不覆盖**。

---

## 1. 在 RK3588 (Ubuntu 20.04 + ROS 2 Foxy) 上编译

安装编译工具与 CycloneDDS（工业 Wi-Fi 下比默认 Fast RTPS 更稳；若未装过旧工程依赖，同步补齐 SNMP/FreeType 开发库）：

```bash
sudo apt update
sudo apt install -y python3-colcon-common-extensions ros-foxy-rmw-cyclonedds-cpp
# 首次在新系统编译 shuttle_core 时需确保已安装（当前纯本地模式默认关闭 MySQL，无需 libmysqlclient-dev；如需恢复数据库同步再安装并加 -DSHUTTLE_ENABLE_MYSQL=ON）：
# sudo apt install -y libsnmp-dev libfreetype6-dev
```

在 **`shuttle_ros2/`** 项目根目录下进入 **`ros2_ws/`** 执行编译：

```bash
cd ros2_ws
# 最终删源码部署，不要加 --symlink-install
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
cd ..
chmod +x scripts/*.sh
```

> 修改 `ros2_ws/src/shuttle_fleet/web/` 下前端或 Python 后，需在 `ros2_ws/` 重新执行 `colcon build --packages-select shuttle_fleet`（或编译时加 `--symlink-install`）。

验证消息定义：

```bash
source ros2_ws/install/setup.bash
ros2 interface show shuttle_msgs/msg/ShuttleState
```

---

## 2. 联调测试（无硬件仿真 & 真车混跑）

以下各终端均在 **`shuttle_ros2/`** 项目根目录执行。

### 2.1 单机无硬件快速联调（同层互订 / 异层屏蔽 / 双色轨迹 / 动态换层）

```bash
# 终端 1：启动 fleet_node + Web（关闭真车 linux_shuttle）
./scripts/run_launch.sh enable_core:=false default_layer:=1

# 终端 2：模拟本车 #3（经 UDP 5002 替代 linux_shuttle，1 层 PES 蓝色轨迹）
source scripts/env.sh
ros2 run shuttle_fleet mock_shuttle_node --ros-args -r __node:=mock_self \
  -p board_id:=3 -p layer:=1 -p start_x:=2 -p start_y:=1 -p end_x:=2 -p end_y:=8 \
  -p task_source:=1 -p battery_pct:=88 -p feed_local_udp:=true

# 终端 3：模拟同层他车 #101（1 层，车端自主橙色轨迹）
source scripts/env.sh
ros2 run shuttle_fleet mock_shuttle_node --ros-args -r __node:=mock_101 \
  -p board_id:=101 -p layer:=1 -p start_x:=4 -p start_y:=2 -p end_x:=4 -p end_y:=7 \
  -p task_source:=2 -p battery_pct:=64

# 终端 4：模拟异层他车 #102（2 层，应被 1 层本车屏蔽）
source scripts/env.sh
ros2 run shuttle_fleet mock_shuttle_node --ros-args -r __node:=mock_102 \
  -p board_id:=102 -p layer:=2 -p start_x:=2 -p start_y:=1 -p end_x:=2 -p end_y:=6 \
  -p task_source:=1 -p battery_pct:=92
```

访问 `http://<工控机IP>:8000` → 切到 **库位地图** 标签页，可看到 1 层的本车 `#3`（蓝线）与他车 `#101`（橙线），2 层的 `#102` 被屏蔽。

测试动态换层（需先 `source scripts/env.sh` 保持同一 `ROS_DOMAIN_ID`）：

```bash
source scripts/env.sh
ros2 param set /mock_self layer 2
```

网页会自动切换到第 2 层，转为显示 `#102` 并屏蔽 `#101`。

### 2.2 1 台真车 + 虚拟他车混跑（单真车验证多车可视化）

手头只有 1 台实车时，可保持真车正常运行，再额外拉起 1～2 台虚拟他车发布同层话题，在真车网页同屏查看真车实跑与虚拟他车轨迹（**切勿给虚拟他车传 `feed_local_udp:=true`**，且 **`board_id` 不能与真车 `runtime/config/config.json` 中的 `board_id` 相同**）：

```bash
# 1. 真车正常启动（拉起双相机 + linux_shuttle + fleet_node + Web）
./scripts/start_ros2.sh

# 2. 新开终端：拉起 1 台同层虚拟他车 #101（沿 X4 转弯主道往返，自主橙色虚线）
source scripts/env.sh
ros2 run shuttle_fleet mock_shuttle_node --ros-args -r __node:=mock_101 \
  -p board_id:=101 -p layer:=1 -p start_x:=4 -p start_y:=2 -p end_x:=4 -p end_y:=9 \
  -p task_source:=2 -p battery_pct:=86

# 3. （可选）再开终端：拉起 1 台异层虚拟他车 #102（2 层，用于确认真车在 1 层时自动屏蔽）
source scripts/env.sh
ros2 run shuttle_fleet mock_shuttle_node --ros-args -r __node:=mock_102 \
  -p board_id:=102 -p layer:=2 -p start_x:=2 -p start_y:=1 -p end_x:=2 -p end_y:=6 \
  -p task_source:=1 -p battery_pct:=92
```

- 打开 `http://<真车IP>:8000` → 切到 **库位地图**，即可同时看到**真车实时位置/轨迹**与**虚拟他车 `#101`**。
- 若在另一台同局域网 Ubuntu/3588 设备上运行虚拟他车，确保 `ROS_DOMAIN_ID` 一致即可跨机验证 Wi-Fi 多机通信。
- 结束模拟时直接在虚拟车终端按 `Ctrl+C`，约 3 秒后虚拟车自动从地图消失，不影响真车继续运行。

---

## 3. 实车启动与运维

### 手工启停与巡检（在 **`shuttle_ros2/`** 根目录执行）

```bash
./scripts/start_ros2.sh      # 后台启动（自动初始化 runtime/ 缺失模板，拉起双相机 ov_v_1/ov_v_3 + linux_shuttle + fleet_node + Web）
./scripts/status_ros2.sh     # 查看进程、避障相机 ArmEntry 状态与本机 127.0.0.1:5001/fleet_state
./scripts/stop_ros2.sh       # 优雅停止全部服务与避障进程
```

> **测试车硬件环境说明（已对齐 `shuttle-本地任务-vis` 测试车）**：
> - **双相机避障**：端口统一为 `14981~14984`（`ov_v=前 14981`、`ov_v_1=后 14982`、`ov_v_2=左 14983`、`ov_v_3=右 14984`）；默认拉起 **`ov_v_1`**（后避障 `14982`）与 **`ov_v_3`**（右避障 `14984`），并校验 **`ArmEntry`** 进程就绪，`ENABLE_OV_V` / `ENABLE_OV_V_2` 默认为 `false`。服务目录默认指向 `/home/linux/linux_shuttle/ov_v*`（可通过 `OV_V_*_DIR` 环境变量覆盖）。无相机纯软件联调可设 `REQUIRE_OV_READY=false` 或传 `enable_core:=false`。
> - **底盘外设与驱动**：索迪龙扫码（**`SCANTYPE = 0`**，实测 `/dev/ttyXRUSB1`）、IO 板串口（实测 `/dev/ttyXRUSB2`）、顶升直行切回无中限位位置模式（`motor_run.h` 注释 **`straight_sensor`**，走 `flex_SD * 10000`）、雷赛伺服清零指令（`can_LS.c` `0x23/0x10/0x26`）、无 485 电池（`task.c` 中已注释电池调用，`battery.{h,c}` 源码保留）、默认 `config.json` 模板已同步本地测试车标定参数。
> - **后续切回盛央四相机现场车**：恢复 `motor_run.h`（开启 `straight_sensor 1`）、`get_obstacle_dis.c`、`motor_run.c`、`task.c`、`scan.h`、`io_rec.h`、`can_LS.c` 中标注的现场车注释（四相机 `14981~14984`、485 电池 `/dev/ttyS1`、国彤扫码、儒竞清零 `0x2B/0x10/0x25`）并将 `ENABLE_OV_V` / `ENABLE_OV_V_2` 设为 `true`。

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

1. 确保每台车 **`runtime/config/config.json`** 中的 **`board_id`** 唯一，且 `scripts/env.sh` 中的 **`ROS_DOMAIN_ID`** 全库一致（默认 `42`）。
2. 若多车在同一 Wi-Fi 下互不可见：
   - 从编译产物复制模板到运行目录：`mkdir -p runtime/config && cp ros2_ws/install/shuttle_fleet/share/shuttle_fleet/config/cyclonedds.xml runtime/config/cyclonedds.xml`；
   - 将 `<NetworkInterfaceAddress>` 绑定为车队 Wi-Fi 网卡名（如 `wlan0`）；
   - 如工业 AP 禁用 UDP 组播，将 `<AllowMulticast>` 改为 `false`，并取消 `<Peers>` 注释填入所有穿梭车 IP。
3. 现场“源码与部署分离”：编译完成后仅保留 `ros2_ws/install/`、`scripts/`、`deploy/` 与 `runtime/`，可安全移除 `ros2_ws/src/`、`ros2_ws/build/` 与 `ros2_ws/log/`。

---

## 5. 纯本地表单任务模式

详细改造设计见 [`docs/本地表单任务兼容改造设计方案.md`](docs/本地表单任务兼容改造设计方案.md)。

- **当前纯本地模式（PES 与 MySQL 入口已注释保留）**：`task.c`、`Parameter_Set.c`、`main.c`、`rssi_collector.c` 中调用 PES TCP 与 MySQL 同步的入口已注释停用，底盘起/终点扫码校验已从 `TCP_UDP_type == 2` 解耦，本地任务照常执行起点与转弯板扫码校验；`runtime/` 中无 `sku_data.csv` 或无待执行任务行时，本地线程静默待命。
- **本地任务配置 (`runtime/config/local_task.conf`)**：默认 `execute_enable=1`、`handover_points=1/1/1`（支持逗号分隔多层交接点）、`db_sync_write_enable=0`；非货位/禁放点统一由 `runtime/position_data.csv` 中的 `location=0` 控制，无需手配 `3/1/1`。
- **本地任务表单 (`runtime/sku_data.csv` → 自动维护 `runtime/task_data.csv`)**：首次启动自动生成仅含表头的空 `runtime/sku_data.csv`（固定表头：`pallet_id,cargo_type,start_point,current_segment,status,target_point,task_id,error_code`，已存在不覆盖；无任务行时静默待命，`task_data.csv` 在首次执行任务时自动创建）。支持 3 种单层任务：
  - **入库（`INxxxxxx`，4 阶段）**：`current_segment` 填 `入库点`，`status` 填 `0`，`target_point` 留空（自动选同层最近可达空货位），示例：`P101,DEMO,1/1/1,入库点,0,,,`
  - **出库（`OUTxxxxxx`，4 阶段）**：将 `status=已存储` 行的 `target_point` 清空（出口交接点 `1/1/1` 需为空闲 `state=0`），完成后移除该行。
  - **无载货 AB 点移动（`MOVxxxxxx`，2 阶段空车移动）**：`current_segment` 填 `移动`，`status` 填 `0`，填写同层起点 A 与终点 B（允许转弯板、通道、交接点或货位；要求空车 `hasrack=0`，不取放货也不改地图占用，车已在 A 时自动跳过首段，完成后移除该行），示例：`M001,MOVE,1/1/1,移动,0,5/8/1,,`
- **本地点位地图 (`runtime/position_data.csv`)**：模板位于 `ros2_ws/src/shuttle_core/config/position_data.csv`（标准 8 列：`xyz,distance_x,distance_y,state,junction,RSSI,pallet_id,location`，兼容旧 5/6/7 列输入），首次启动自动拷贝至 `runtime/position_data.csv`，热力图同步兼容 6/7/8 列。上车前请按现场实物核对 `runtime/position_data.csv` 中的 `state` 与 `pallet_id`。
- **本地任务异常处理**：遇车辆故障、急停、货位阻塞或转弯板扫码冲突时，本地任务立即将 `runtime/task_data.csv` 与 `runtime/sku_data.csv` 标为 `失败` 并暂停后续队列；人工清错、核对现场并删除或重置 `runtime/sku_data.csv` 中的失败行即可重新下发（`runtime/task_data.csv` 中的历史失败流水仅作留痕，不再阻塞新任务，无需手动清理）。
