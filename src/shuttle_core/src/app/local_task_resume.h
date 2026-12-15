/**
 * @file local_task_resume.h
 * @brief 本地任务异常恢复判定模块的公共接口
 *
 * 定义任务运行态分类和取放货恢复对账结果，供任务规划器统一使用。
 */

#ifndef LOCAL_TASK_RESUME_H
#define LOCAL_TASK_RESUME_H

#define LOCAL_TASK_ERROR_BYTES 6

typedef enum
{
    LOCAL_TASK_RUNTIME_READY = 0,
    LOCAL_TASK_RUNTIME_PAUSED,
    LOCAL_TASK_RUNTIME_FAILED
} LocalTaskRuntimeState;

typedef enum
{
    LOCAL_TASK_LOAD_RETRY = 0,
    LOCAL_TASK_LOAD_COMPLETED,
    LOCAL_TASK_LOAD_INCONSISTENT
} LocalTaskLoadReconcile;

/*
 * PES视角不区分车辆故障编号：车辆故障或模式未就绪统一返回PAUSED，
 * 地图遍历等与本地任务互斥的运行状态返回FAILED。
 */
LocalTaskRuntimeState LocalTaskResume_ClassifyRuntime(
    int err_total, int run_mode, int web_mode, int run_all_map,
    const unsigned char err_state[LOCAL_TASK_ERROR_BYTES]);

/* 1/2/3分别是横行、空车直行和载货顶起三个可确认的稳定位置。 */
int LocalTaskResume_IsJackStable(int jack_dir);

/*
 * action_is_pickup非0表示取货，否则表示放货。
 * 返回RETRY仅表示当前物理状态明确允许重新下发；COMPLETED表示物理动作已完成。
 */
LocalTaskLoadReconcile LocalTaskResume_ReconcileLoad(
    int action_is_pickup, int hasrack, int point_state, int jack_dir);

#endif
