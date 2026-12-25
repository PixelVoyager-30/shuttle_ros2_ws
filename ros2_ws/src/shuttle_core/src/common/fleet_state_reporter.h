#ifndef SHUTTLE_CORE_FLEET_STATE_REPORTER_H_
#define SHUTTLE_CORE_FLEET_STATE_REPORTER_H_

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// 与 shuttle_fleet/include/shuttle_fleet/local_state_protocol.h 保持字节级一致
#define SHUTTLE_LOCAL_STATE_HOST          "127.0.0.1"
#define SHUTTLE_LOCAL_STATE_UDP_PORT      5002
#define SHUTTLE_LOCAL_STATE_MAGIC         0x53485554u  // "SHUT"
#define SHUTTLE_LOCAL_STATE_VERSION_V1    1u
#define SHUTTLE_LOCAL_STATE_VERSION       2u
#define SHUTTLE_LOCAL_STATE_MAX_WAYPOINTS 16u

// 任务/轨迹来源枚举
#define SHUTTLE_TASK_SOURCE_NONE          0u
#define SHUTTLE_TASK_SOURCE_PES           1u  // 上位机 PES/WCS 下发
#define SHUTTLE_TASK_SOURCE_SELF          2u  // 车端自主规划/遍历

// 车辆状态枚举（对齐华德 RCS 协议 carState）
#define SHUTTLE_CAR_STATE_UNKNOWN         0u
#define SHUTTLE_CAR_STATE_READY           1u  // 就绪
#define SHUTTLE_CAR_STATE_BUSY            2u  // 任务中
#define SHUTTLE_CAR_STATE_CHARGING        3u  // 充电中
#define SHUTTLE_CAR_STATE_CONTROL         4u  // 管制/手动
#define SHUTTLE_CAR_STATE_ERROR           5u  // 异常

typedef struct __attribute__((packed)) {
    uint8_t x;
    uint8_t y;
    uint8_t z;
} ShuttleLocalPathPoint;

typedef struct __attribute__((packed)) {
    uint32_t magic;            // SHUTTLE_LOCAL_STATE_MAGIC
    uint16_t version;          // SHUTTLE_LOCAL_STATE_VERSION (2)
    uint16_t board_id;         // 车辆唯一编号 (FlashInfo.board_id)

    uint8_t  cur_x;            // 当前逻辑坐标 X
    uint8_t  cur_y;            // 当前逻辑坐标 Y
    uint8_t  cur_z;            // 当前逻辑坐标 Z (楼层号)

    uint8_t  has_trajectory;   // 0=无移动轨迹, 1=存在移动轨迹
    uint8_t  start_x;          // 轨迹总起点 X
    uint8_t  start_y;          // 轨迹总起点 Y
    uint8_t  start_z;          // 轨迹总起点 Z
    uint8_t  end_x;            // 轨迹总终点 X
    uint8_t  end_y;            // 轨迹总终点 Y
    uint8_t  end_z;            // 轨迹总终点 Z

    uint8_t  task_source;      // 0=NONE, 1=PES, 2=SELF
    uint8_t  car_state;        // 0..5
    uint8_t  move_dir;         // 0=静止, 1=后, 2=前, 3=左, 4=右
    uint8_t  run_mode;         // 0=手动, 1=自动
    uint8_t  is_moving;        // 0=静止, 1=移动中
    uint8_t  has_rack;         // 0=空载, 1=载货
    uint8_t  has_error;        // 0=正常, 1=故障
    uint8_t  battery_pct;      // 电量百分比 0~100
    uint8_t  is_charging;      // 0=未充电, 1=充电中
    uint8_t  waypoint_count;   // 完整折线关键点数 (0 或 2..SHUTTLE_LOCAL_STATE_MAX_WAYPOINTS)
    uint64_t timestamp_ms;     // UTC 毫秒时间戳
    ShuttleLocalPathPoint waypoints[SHUTTLE_LOCAL_STATE_MAX_WAYPOINTS]; // 完整折线关键点
} ShuttleLocalStatePacket;

_Static_assert(sizeof(ShuttleLocalStatePacket) == 84,
               "ShuttleLocalStatePacket size must remain 84 bytes");

// 初始化本机 UDP 状态上报（非阻塞，失败不影响车辆作业）
// 可通过环境变量 SHUTTLE_FLEET_UDP_HOST / SHUTTLE_FLEET_UDP_PORT 覆盖目标地址
int Fleet_Reporter_Init(void);

// 写入当前本地规划的完整折线关键点（至少 2 个有效点且起终点不同），用于 Web 完整路径展示
void Fleet_Reporter_SetPlannedPath(const ShuttleLocalPathPoint *points,
                                   size_t count,
                                   uint8_t task_source);

// 清空当前本地规划折线（单程结束、异常中断、切手动或退出时调用）
void Fleet_Reporter_ClearPlannedPath(void);

// 在主循环（50ms）中调用，默认每 2 周期（~100ms）发送一次状态帧
void Fleet_Reporter_Publish(void);

// 关闭 UDP socket 并清理状态
void Fleet_Reporter_Close(void);

#ifdef __cplusplus
}
#endif

#endif  // SHUTTLE_CORE_FLEET_STATE_REPORTER_H_
