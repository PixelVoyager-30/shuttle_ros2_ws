#ifndef SHUTTLE_FLEET_LOCAL_STATE_PROTOCOL_H_
#define SHUTTLE_FLEET_LOCAL_STATE_PROTOCOL_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// linux_shuttle (C) -> fleet_node (C++ rclcpp) 本机状态上报协议

// core pkg 默认将数据发往本机 127.0.0.1:5002，fleet_node 在这个端口接收
#define SHUTTLE_LOCAL_STATE_HOST          "127.0.0.1"
#define SHUTTLE_LOCAL_STATE_UDP_PORT      5002
// 固定包头校验码（即 ASCII 字符 "SHUT" 的十六进制）；fleet_node 收包时先核对它，过滤误发的无效 UDP 数据
#define SHUTTLE_LOCAL_STATE_MAGIC         0x53485554u  // "SHUT"
#define SHUTTLE_LOCAL_STATE_VERSION_V1    1u
#define SHUTTLE_LOCAL_STATE_VERSION       2u
#define SHUTTLE_LOCAL_STATE_V1_SIZE       36u
#define SHUTTLE_LOCAL_STATE_MAX_WAYPOINTS 16u

// 任务/轨迹来源，与 shuttle_msgs/msg/ShuttleState.msg 一致
#define SHUTTLE_TASK_SOURCE_NONE          0u
#define SHUTTLE_TASK_SOURCE_PES           1u
#define SHUTTLE_TASK_SOURCE_SELF          2u

// 车辆状态枚举，与华德 RCS carState 及 ShuttleState.msg 一致
#define SHUTTLE_CAR_STATE_UNKNOWN         0u
#define SHUTTLE_CAR_STATE_READY           1u
#define SHUTTLE_CAR_STATE_BUSY            2u
#define SHUTTLE_CAR_STATE_CHARGING        3u
#define SHUTTLE_CAR_STATE_CONTROL         4u
#define SHUTTLE_CAR_STATE_ERROR           5u   // 数字后缀 u 表示无符号整数 unsigned

typedef struct __attribute__((packed)) {
    uint8_t x;
    uint8_t y;
    uint8_t z;
} ShuttleLocalPathPoint;

typedef struct __attribute__((packed)) {
    uint32_t magic;            // SHUTTLE_LOCAL_STATE_MAGIC
    uint16_t version;          // SHUTTLE_LOCAL_STATE_VERSION (2)
    uint16_t board_id;         // 车辆编号 (config.json -> board_id)

    uint8_t  cur_x;            // 当前逻辑坐标 X
    uint8_t  cur_y;            // 当前逻辑坐标 Y
    uint8_t  cur_z;            // 当前逻辑坐标 Z (楼层号)

    uint8_t  has_trajectory;   // 0=无有效轨迹, 1=存在移动轨迹
    uint8_t  start_x;          // 轨迹总起点 X
    uint8_t  start_y;          // 轨迹总起点 Y
    uint8_t  start_z;          // 轨迹总起点 Z
    uint8_t  end_x;            // 轨迹总终点 X
    uint8_t  end_y;            // 轨迹总终点 Y
    uint8_t  end_z;            // 轨迹总终点 Z

    uint8_t  task_source;      // 0=无任务, 1=PES下发, 2=车端自主
    uint8_t  car_state;        // 0=未知, 1=就绪, 2=任务中, 3=充电中, 4=管制/手动, 5=异常
    uint8_t  move_dir;         // 0=静止, 1=后, 2=前, 3=左, 4=右
    uint8_t  run_mode;         // 0=手动, 1=自动
    uint8_t  is_moving;        // 0=静止, 1=移动中
    uint8_t  has_rack;         // 0=空载, 1=载货
    uint8_t  has_error;        // 0=无故障, 1=有故障
    uint8_t  battery_pct;      // 电量百分比 0~100
    uint8_t  is_charging;      // 0=未充电, 1=充电中
    uint8_t  waypoint_count;   // 完整折线关键点数 (0 或 2..SHUTTLE_LOCAL_STATE_MAX_WAYPOINTS)
    uint64_t timestamp_ms;     // 采样 UTC 毫秒时间戳
    ShuttleLocalPathPoint waypoints[SHUTTLE_LOCAL_STATE_MAX_WAYPOINTS]; // 完整折线关键点
} ShuttleLocalStatePacket;

#ifdef __cplusplus
static_assert(sizeof(ShuttleLocalStatePacket) == 84,
              "ShuttleLocalStatePacket size must remain 84 bytes");
#else
_Static_assert(sizeof(ShuttleLocalStatePacket) == 84,
               "ShuttleLocalStatePacket size must remain 84 bytes");
#endif

#ifdef __cplusplus
}
#endif

#endif  // SHUTTLE_FLEET_LOCAL_STATE_PROTOCOL_H_
