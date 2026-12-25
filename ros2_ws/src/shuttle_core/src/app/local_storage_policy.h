#ifndef LOCAL_STORAGE_POLICY_H
#define LOCAL_STORAGE_POLICY_H

#include <string.h>

#include "local_task_config.h"

// 储位与出入库交接点策略，由选位、任务读取、恢复和放货共用：
// - 出入库交接点由 config/local_task.conf 的 handover_points 配置（默认 1/1/1）；
// - 某点位是否为合法可放货储位统一由数据库 gb_resource_position.location=1 决定。

static inline int LocalStorage_IsOutboundTask(const char* task_id)
{
    return task_id && strncmp(task_id, "OUT", 3) == 0;
}

// 判断是否为空车点对点移动任务（MOV 前缀，不取放货、不占储位）。
static inline int LocalStorage_IsMoveOnlyTask(const char* task_id)
{
    return task_id && strncmp(task_id, "MOV", 3) == 0;
}

// 仅按交接点策略判断点位能否作为普通储位（入库不选交接点）。
static inline int LocalStorage_CanStoreByPolicy(int x, int y, int z)
{
    return !LocalTaskConfig_IsHandoverPoint(x, y, z);
}

// 完整储位判定：数据库 location==1 且非固定交接点。
static inline int LocalStorage_CanStore(int x, int y, int z, int location)
{
    return location == 1 && LocalStorage_CanStoreByPolicy(x, y, z);
}

// 仅按交接点策略判断是否允许放货（在未读取地图 location 前做前置拦截）。
static inline int LocalStorage_CanDropByPolicy(const char* task_id, int x, int y, int z)
{
    // OUT 前缀主任务允许在配置的交接点卸货完成交接；IN 及其他任务不可把交接点当储位。
    return LocalStorage_CanStoreByPolicy(x, y, z) ||
           (LocalStorage_IsOutboundTask(task_id) &&
            LocalTaskConfig_IsHandoverPoint(x, y, z));
}

// 完整放货合法性判定：
// - OUT 主任务落在交接点时放行（无论交接点在数据库 location 为 0 还是 1）；
// - 其他所有放货目标必须满足 location == 1 且非交接点。
static inline int LocalStorage_CanDrop(const char* task_id, int x, int y, int z, int location)
{
    if (LocalStorage_IsOutboundTask(task_id) &&
        LocalTaskConfig_IsHandoverPoint(x, y, z))
        return 1;
    return LocalStorage_CanStore(x, y, z, location);
}

// 按楼层 z 获取该层的出库交接点；未配置返回 0。
static inline int LocalStorage_GetOutboundPoint(int z, int* out_x, int* out_y)
{
    return LocalTaskConfig_GetHandoverPointForLayer(z, out_x, out_y);
}

#endif
