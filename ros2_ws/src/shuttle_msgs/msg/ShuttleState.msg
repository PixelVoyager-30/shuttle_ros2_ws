# 四向穿梭车同层多机共享状态消息 (ROS 2 Foxy)

# 消息发布时间戳
builtin_interfaces/Time stamp

# 车辆唯一编号（与 config.json 中 board_id 一致）
uint16 board_id

# 当前逻辑坐标 (X, Y, Z)，Z 为楼层号
uint8 cur_x
uint8 cur_y
uint8 cur_z

# 当前有效移动轨迹（总起点 -> 总终点）
bool has_trajectory
uint8 start_x
uint8 start_y
uint8 start_z
uint8 end_x
uint8 end_y
uint8 end_z

# 完整规划折线关键点序列（含起点、转弯点、终点；三数组等长，长度 < 2 时退化为 start -> end）
uint8[] path_x
uint8[] path_y
uint8[] path_z

# 轨迹/任务来源（用于 Web 双色轨迹标记）
uint8 TASK_SOURCE_NONE = 0
uint8 TASK_SOURCE_PES  = 1   # 上位机 PES 下发
uint8 TASK_SOURCE_SELF = 2   # 车端自主规划
uint8 task_source

# 车辆运行状态常量（对齐华德 RCS 协议 carState 定义）
uint8 CAR_STATE_UNKNOWN  = 0
uint8 CAR_STATE_READY    = 1  # 就绪
uint8 CAR_STATE_BUSY     = 2  # 任务中
uint8 CAR_STATE_CHARGING = 3  # 充电中
uint8 CAR_STATE_CONTROL  = 4  # 管制/手动
uint8 CAR_STATE_ERROR    = 5  # 异常
uint8 car_state

# 运动细节
uint8 move_dir       # 0=静止, 1=后(Run_Z_F), 2=前(Run_Z_B), 3=左(Run_H_L), 4=右(Run_H_R)
uint8 run_mode       # 0=手动, 1=自动
bool is_moving       # 是否正在移动
bool has_rack        # 是否带货
bool has_error       # 是否存在故障

# 电池状态
uint8 battery_pct    # 电池电量百分比 (0~100)
bool is_charging     # 是否充电中
