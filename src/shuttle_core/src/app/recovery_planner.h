#ifndef RECOVERY_PLANNER_H
#define RECOVERY_PLANNER_H

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

// 规划结果中的单个相邻点位。
typedef struct
{
    int x;
    int y;
    int z;
    int junction;
} RecoveryPathPoint;

// C++规划器返回给C状态机的路径。
typedef struct
{
    RecoveryPathPoint* points;        // 完整相邻点路径，用于校验连通性和障碍物
    size_t count;                     // 完整路径点数量（包含起点和终点）
    RecoveryPathPoint* waypoints;     // 压缩后的执行关键点，只保留起点、转弯点和终点
    size_t waypoint_count;            // 执行关键点数量，移动段数为 waypoint_count - 1
    int target_rssi;                  // 目标点的 RSSI 信号值
    long long total_distance;         // 从起点到目标点的总物理距离
} RecoveryPlanResult;

enum
{
    RECOVERY_PLAN_OK = 0,                  // 规划成功
    RECOVERY_PLAN_INVALID_ARGUMENT = -1,   // 入参非法（空文件路径、坐标 ≤ 0 等）
    RECOVERY_PLAN_INVALID_CSV = -2,        // CSV 格式错误
    RECOVERY_PLAN_START_NOT_FOUND = -3,    // 当前点位不在 CSV 中
    RECOVERY_PLAN_NO_TARGET = -4,          // 没有可达的带有效 RSSI 的目标点
    RECOVERY_PLAN_NO_PATH = -5,            // A* 算法未能找到路径
    RECOVERY_PLAN_NO_MEMORY = -6,          // 内存分配失败
    RECOVERY_PLAN_INTERNAL_ERROR = -7,     // 未知异常
    RECOVERY_PLAN_TARGET_NOT_FOUND = -8,   // 指定目标不在当前层地图中
    RECOVERY_PLAN_TARGET_BLOCKED = -9      // 指定目标在当前载货状态下不可通行
};

// 从六列CSV规划到最佳RSSI点；当前位置只作为起点，不参与目标选择。
// RSSI数值越大、越接近0表示信号越强；同RSSI依次选择距离短、直线段少的路径。
// points保存完整相邻路径，waypoints保存压缩后的直线段关键点。
// 调用成功后必须使用RecoveryPlanner_FreeResult()释放结果。
int RecoveryPlanner_Plan(const char* csv_file,
                         int start_x, int start_y, int start_z,
                         int hasrack,
                         RecoveryPlanResult* out_result,
                         char* error_text, size_t error_text_size);

// 规划到调用方指定的同层目标点。目标点不要求具备RSSI；路径代价仍优先物理
// 距离，距离相同时优先直线段更少的路径。起终点相同时返回一个点的零距离路径。
int RecoveryPlanner_PlanToTarget(const char* csv_file,
                                 int start_x, int start_y, int start_z,
                                 int hasrack,
                                 int target_x, int target_y, int target_z,
                                 RecoveryPlanResult* out_result,
                                 char* error_text, size_t error_text_size);

// 释放规划结果并清零结构体。
void RecoveryPlanner_FreeResult(RecoveryPlanResult* result);

#ifdef __cplusplus
}
#endif

#endif // RECOVERY_PLANNER_H
