/**
 * @file local_task_planner.h
 * @brief 本地任务规划与执行模块的公共接口
 *
 * 定义本地四阶段任务的业务阶段、异常原因与最近一次异常快照查询接口（已关闭网页异常恢复）。
 */

#ifndef LOCAL_TASK_PLANNER_H
#define LOCAL_TASK_PLANNER_H

#ifdef __cplusplus
extern "C" {
#endif

#define LOCAL_TASK_PUBLIC_ID_MAX 64

/*
 * 任务异常状态枚举（网页异常恢复已移除，保留终态诊断状态用于快照查询）：
 * 0空闲、1等待工作人员(历史保留)、2校验中(历史保留)、3车辆未就绪(历史保留)、
 * 4失败/校验失败、5恢复中(历史保留)。
 */
typedef enum
{
    LOCAL_TASK_RECOVERY_IDLE = 0,
    LOCAL_TASK_RECOVERY_WAIT_OPERATOR = 1,
    LOCAL_TASK_RECOVERY_VALIDATING = 2,
    LOCAL_TASK_RECOVERY_VEHICLE_NOT_READY = 3,
    LOCAL_TASK_RECOVERY_VALIDATION_FAILED = 4,
    LOCAL_TASK_RECOVERY_RESUMING = 5
} LocalTaskRecoveryState;

typedef enum
{
    LOCAL_TASK_BUSINESS_NONE = 0,
    LOCAL_TASK_BUSINESS_MOVE_TO_PICKUP = 1,
    LOCAL_TASK_BUSINESS_PICKUP = 2,
    LOCAL_TASK_BUSINESS_MOVE_TO_DROPOFF = 3,
    LOCAL_TASK_BUSINESS_DROPOFF = 4
} LocalTaskBusinessPhase;

typedef enum
{
    LOCAL_TASK_EXCEPTION_NONE = 0,
    LOCAL_TASK_EXCEPTION_NO_PATH = 1,
    LOCAL_TASK_EXCEPTION_NOT_ARRIVED = 2,
    LOCAL_TASK_EXCEPTION_PICKUP_EMPTY = 3,
    LOCAL_TASK_EXCEPTION_PICKUP_FAILED = 4,
    LOCAL_TASK_EXCEPTION_DROPOFF_OCCUPIED = 5,
    LOCAL_TASK_EXCEPTION_DROPOFF_FAILED = 6,
    LOCAL_TASK_EXCEPTION_TASK_EDIT_INVALID = 7,
    LOCAL_TASK_EXCEPTION_STATE_INCONSISTENT = 8,
    LOCAL_TASK_EXCEPTION_DATA_COMMIT_FAILED = 9
} LocalTaskExceptionReason;

typedef enum
{
    LOCAL_TASK_VALIDATION_NONE = 0,
    LOCAL_TASK_VALIDATION_OK = 1,
    LOCAL_TASK_VALIDATION_VEHICLE_NOT_READY = 2,
    LOCAL_TASK_VALIDATION_TASK_INVALID = 3,
    LOCAL_TASK_VALIDATION_POINT_INVALID = 4,
    LOCAL_TASK_VALIDATION_STATE_CONFLICT = 5,
    LOCAL_TASK_VALIDATION_NO_PATH = 6,
    LOCAL_TASK_VALIDATION_STORAGE_ERROR = 7
} LocalTaskValidationResult;

typedef enum
{
    LOCAL_TASK_ACK_NONE = 0,
    LOCAL_TASK_ACK_ACCEPTED = 1,
    LOCAL_TASK_ACK_STALE_GENERATION = 2,
    LOCAL_TASK_ACK_INVALID_ACTION = 3,
    LOCAL_TASK_ACK_NOT_WAITING = 4
} LocalTaskAckResult;

typedef struct
{
    LocalTaskRecoveryState state;
    LocalTaskBusinessPhase phase;
    LocalTaskExceptionReason reason;
    LocalTaskValidationResult validation;
    unsigned int exception_generation;
    unsigned short acknowledged_request_seq;
    unsigned int acknowledged_exception_generation;
    LocalTaskAckResult acknowledged_result;
    unsigned int task_index;
    int resumable;
    char task_id[LOCAL_TASK_PUBLIC_ID_MAX];
} LocalTaskExceptionSnapshot;

/* 等待扫码或进程内非转弯板交接定位有效、停车、自动及网页激活且无故障；停止时返回0。 */
int LocalTaskPlanner_WaitUntilReady(void);

int LocalTaskPlanner_RunTaskOnce(const char* task_file, const char* map_file,
                                 const char* parent_task_id);

/* 请求停止等待和后续下发；不发送急停，也不主动取消已经下发的动作。 */
void LocalTaskPlanner_RequestStop(void);

/* 获取当前任务异常状态。 */
LocalTaskRecoveryState LocalTaskPlanner_GetRecoveryStatus(void);

/* 在同一把锁内读取最近一次任务异常快照（供运行日志或诊断读取）。 */
void LocalTaskPlanner_GetExceptionSnapshot(LocalTaskExceptionSnapshot* snapshot);

#ifdef __cplusplus
}
#endif

#endif // LOCAL_TASK_PLANNER_H
