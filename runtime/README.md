# 现场运行数据目录 (`SHUTTLE_WORK_DIR`)

本目录是车端默认的可写运行根目录，与只读源码和 ROS 2 编译区（`../ros2_ws/`）完全分离：

- **首次启动自动初始化**：执行 `./scripts/start_ros2.sh` 或 `./scripts/run_launch.sh` 时，若本目录缺少配置文件或初始点位地图，会自动从 `../ros2_ws/install/shuttle_core/share/shuttle_core/config/` 复制默认模板：
  - `config/config.json`（每台车独有的 `board_id` 与机械标定参数）
  - `config/local_task.conf`（本地任务配置）
  - `config/rssi.conf`（热力图色标配置）
  - `position_data.csv`（8 列点位与货位状态表）
  - `sku_data.csv`（仅含 8 列表头的空任务表，无默认任务行，避免误触发）
- **升级代码不覆盖现场数据**：上述文件一旦存在，脚本绝不覆盖；且本目录内除本 `README.md` 外的所有配置、CSV 表单（`position_data.csv` / `sku_data.csv` / `task_data.csv`）与运行日志（`logs/`）均已被 `.gitignore` 忽略，不随 Git 提交或覆盖。
- **支持外置目录**：如需把现场数据放到仓库外（如 `/home/linux/shuttle_data`），启动前设置环境变量 `export SHUTTLE_WORK_DIR=/home/linux/shuttle_data` 即可。
