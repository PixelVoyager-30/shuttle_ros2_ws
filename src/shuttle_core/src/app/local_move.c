/**
 * @file local_move.c
 * @brief 本地移动与取放货动作下发
 *
 * 将本地动作转换为内部 RCS 协议帧并通过 RcsAcceptLocalFrame() 受理，
 * 与 PES 的 Rcs_shuttle_with_source(..., PES) 通道解耦并自动标记车端自主来源。
 */

#include "local_move.h"
#include "local_execution.h"

#include <limits.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>

#include "distance_calculator.h"
#include "rcs.h"
#include "rcs_local.h"
#include "../common/log.h"
#include "../common/typestr.h"

static pthread_mutex_t g_local_move_mutex = PTHREAD_MUTEX_INITIALIZER;
static unsigned char g_local_task_no = 0;

// 生成递增的本地子任务编号（1~255 循环，跳过 0 且避免与当前正在执行的编号重复）
static unsigned char NextLocalTaskNo(unsigned char current_task_no)
{
    ++g_local_task_no;
    if (g_local_task_no == 0)
        ++g_local_task_no;
    if (g_local_task_no == current_task_no)
    {
        ++g_local_task_no;
        if (g_local_task_no == 0)
            ++g_local_task_no;
    }
    return g_local_task_no;
}

// 根据起终点逻辑坐标判断直线行驶方向（同层且只能沿 X 或 Y 单轴移动）
static int ResolveDirection(const LocalMovePoint* start, const LocalMovePoint* end)
{
    if (start->x == end->x && start->y < end->y)
        return Run_H_R;
    if (start->x == end->x && start->y > end->y)
        return Run_H_L;
    if (start->y == end->y && start->x > end->x)
        return Run_Z_F;
    if (start->y == end->y && start->x < end->x)
        return Run_Z_B;
    return 0;
}

int LocalMove_Dispatch(const LocalMovePoint* start,
                       const LocalMovePoint* end,
                       int hasrack, int destination_junction)
{
    HDRecMod task;
    char start_code[32];
    char end_code[32];
    int direction;
    int distance;
    int rcs_result;
    unsigned char current_task_no;
    unsigned short length;
    unsigned short protocol_length = 0;
    unsigned int protocol_distance = 0;

    // 1. 校验起终点坐标合法且在同一楼层
    if (!start || !end || start->z != end->z ||
        start->x <= 0 || start->x > UCHAR_MAX ||
        start->y <= 0 || start->y > UCHAR_MAX ||
        start->z <= 0 || start->z > UCHAR_MAX ||
        end->x <= 0 || end->x > UCHAR_MAX ||
        end->y <= 0 || end->y > UCHAR_MAX ||
        end->z <= 0 || end->z > UCHAR_MAX)
        return LOCAL_MOVE_ERROR;

    direction = ResolveDirection(start, end);
    if (direction == 0)
        return LOCAL_MOVE_ERROR;

    // 2. 查本地点位表计算本段物理距离（毫米）
    snprintf(start_code, sizeof(start_code), "%d/%d/%d", start->x, start->y, start->z);
    snprintf(end_code, sizeof(end_code), "%d/%d/%d", end->x, end->y, end->z);
    distance = GetDistanceFromLocal(start_code, end_code);
    if (distance <= 0)
    {
        LOG_ERROR("[local_move] 点段距离无效: %s -> %s, distance=%d",
                  start_code, end_code, distance);
        return LOCAL_MOVE_ERROR;
    }

    // 3. 取得下发占用后，核对车辆处于无故障、自动激活、已停车且起点与载货状态吻合
    if (!LocalExecution_TryAdmission()) return LOCAL_MOVE_BUSY;
    pthread_mutex_lock(&g_local_move_mutex);
    pthread_mutex_lock(&RamData_mutex);
    if (RamData.err_total != 0 || RamData.run_mode != 1 ||
        RamData.web_mode != 1 || RamData.run_all_map != 0 ||
        RamData.hasrack != (hasrack ? 1 : 0) ||
        RamData.run_begin != order_stop ||
        RamData.TP_target_point[0] != start->x ||
        RamData.TP_target_point[1] != start->y ||
        RamData.TP_target_point[2] != start->z)
    {
        pthread_mutex_unlock(&RamData_mutex);
        pthread_mutex_unlock(&g_local_move_mutex);
        LocalExecution_EndAdmission();
        return LOCAL_MOVE_BUSY;
    }
    current_task_no = RamData.taskNo;
    pthread_mutex_unlock(&RamData_mutex);

    current_task_no = NextLocalTaskNo(current_task_no);

    // 4. 组装内部移动指令帧并交由 RcsAcceptLocalFrame() 写入底盘运行状态
    memset(&task, 0, sizeof(task));
    length = (unsigned short)sizeof(task);
    task.firstFrame = 0x20cd;
    RevCopyRam((unsigned char*)&length, (unsigned char*)&protocol_length, 2);
    task.length = protocol_length;
    task.seqNo = 0;
    task.deviveType = 1;
    task.deviceNo = FlashInfo.board_id;
    task.taskNo = current_task_no;
    task.taskType = (unsigned char)direction;
    RevCopyRam((unsigned char*)&distance, (unsigned char*)&protocol_distance, 4);
    task.distance = protocol_distance;
    task.start_point[0] = (unsigned char)start->x;
    task.start_point[1] = (unsigned char)start->y;
    task.start_point[2] = (unsigned char)start->z;
    task.end_point[0] = (unsigned char)end->x;
    task.end_point[1] = (unsigned char)end->y;
    task.end_point[2] = (unsigned char)end->z;
    task.hasrack = hasrack ? 1 : 0;
    task.zhuanwanban = destination_junction == 1 ? 1 : 0;
    task.endFrame[0] = 0x02;
    task.endFrame[1] = 0xba;

    rcs_result = RcsAcceptLocalFrame((const unsigned char*)&task, (int)sizeof(task));
    pthread_mutex_unlock(&g_local_move_mutex);
    LocalExecution_EndAdmission();

    if (rcs_result != 0)
    {
        LOG_WARN("[local_move] 任务被拒绝: %s -> %s", start_code, end_code);
        return LOCAL_MOVE_BUSY;
    }

    LOG_INFO("[local_move] 已下发: %s -> %s, direction=%d, distance=%d, hasrack=%d, junction=%d",
             start_code, end_code, direction, distance,
             hasrack ? 1 : 0, destination_junction == 1 ? 1 : 0);
    return LOCAL_MOVE_DISPATCHED;
}

int LocalLoadAction_Dispatch(const LocalMovePoint* point,
                             int action, int destination_junction)
{
    HDRecMod task;
    int rcs_result;
    unsigned char current_task_no;
    unsigned short length;
    unsigned short protocol_length = 0;

    // 1. 校验取/放货动作类型和点位坐标合法
    if (!point || (action != LOCAL_LOAD_PICKUP && action != LOCAL_LOAD_DROPOFF) ||
        point->x <= 0 || point->x > UCHAR_MAX ||
        point->y <= 0 || point->y > UCHAR_MAX ||
        point->z <= 0 || point->z > UCHAR_MAX)
        return LOCAL_MOVE_ERROR;

    // 2. 取得下发占用后，核对车辆就绪、停在目标点且载货状态满足动作前提（取货需空车、放货需有货）
    if (!LocalExecution_TryAdmission()) return LOCAL_MOVE_BUSY;
    pthread_mutex_lock(&g_local_move_mutex);
    pthread_mutex_lock(&RamData_mutex);
    if (RamData.err_total != 0 || RamData.run_mode != 1 ||
        RamData.web_mode != 1 || RamData.run_all_map != 0 ||
        RamData.hasrack != (action == LOCAL_LOAD_PICKUP ? 0 : 1) ||
        RamData.run_begin != order_stop ||
        RamData.TP_target_point[0] != point->x ||
        RamData.TP_target_point[1] != point->y ||
        RamData.TP_target_point[2] != point->z)
    {
        pthread_mutex_unlock(&RamData_mutex);
        pthread_mutex_unlock(&g_local_move_mutex);
        LocalExecution_EndAdmission();
        return LOCAL_MOVE_BUSY;
    }
    current_task_no = NextLocalTaskNo(RamData.taskNo);
    pthread_mutex_unlock(&RamData_mutex);

    // 3. 组装内部顶升指令帧（起点与终点相同）并提交底盘执行
    memset(&task, 0, sizeof(task));
    length = (unsigned short)sizeof(task);
    task.firstFrame = 0x20cd;
    RevCopyRam((unsigned char*)&length, (unsigned char*)&protocol_length, 2);
    task.length = protocol_length;
    task.seqNo = 0;
    task.deviveType = 1;
    task.deviceNo = FlashInfo.board_id;
    task.taskNo = current_task_no;
    task.taskType = (unsigned char)action;
    task.start_point[0] = (unsigned char)point->x;
    task.start_point[1] = (unsigned char)point->y;
    task.start_point[2] = (unsigned char)point->z;
    task.end_point[0] = (unsigned char)point->x;
    task.end_point[1] = (unsigned char)point->y;
    task.end_point[2] = (unsigned char)point->z;
    task.hasrack = action == LOCAL_LOAD_PICKUP ? 1 : 0;
    task.zhuanwanban = destination_junction == 1 ? 1 : 0;
    task.endFrame[0] = 0x02;
    task.endFrame[1] = 0xba;

    rcs_result = RcsAcceptLocalFrame((const unsigned char*)&task, (int)sizeof(task));
    pthread_mutex_unlock(&g_local_move_mutex);
    LocalExecution_EndAdmission();
    if (rcs_result != 0)
        return LOCAL_MOVE_BUSY;

    LOG_INFO("[local_move] 已下发%s: point=%d/%d/%d, expected_hasrack=%d",
             action == LOCAL_LOAD_PICKUP ? "取货" : "放货",
             point->x, point->y, point->z,
             action == LOCAL_LOAD_PICKUP ? 1 : 0);
    return LOCAL_MOVE_DISPATCHED;
}
