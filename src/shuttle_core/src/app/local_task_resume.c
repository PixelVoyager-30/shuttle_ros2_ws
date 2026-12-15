/**
 * @file local_task_resume.c
 * @brief 本地任务异常恢复判定模块
 *
 * 从PES视角判断任务阶段是否具备继续执行条件，并对取放货的载货、
 * 货位和顶升状态进行对账；不识别或处理具体车辆故障。
 */

#include "local_task_resume.h"

#include <stddef.h>

/* 将车辆故障和模式状态归为可执行、暂停或不可恢复三类。 */
LocalTaskRuntimeState LocalTaskResume_ClassifyRuntime(
    int err_total, int run_mode, int web_mode, int run_all_map,
    const unsigned char err_state[LOCAL_TASK_ERROR_BYTES])
{
    int index;
    int error_seen = 0;

    if (!err_state || run_all_map != 0)
        return LOCAL_TASK_RUNTIME_FAILED;

    for (index = 0; index < LOCAL_TASK_ERROR_BYTES; ++index)
        if (err_state[index] != 0)
            error_seen = 1;

    /*
     * PES视角只判断当前任务阶段是否具备继续执行条件。
     * 任一车辆故障状态或非自动状态都表示阶段暂时不能完成；
     * 恢复按钮不会清错，真实车辆条件必须在再次校验时已经恢复。
     */
    if (err_total != 0 || error_seen)
        return LOCAL_TASK_RUNTIME_PAUSED;
    if (run_mode != 1 || web_mode != 1)
        return LOCAL_TASK_RUNTIME_PAUSED;
    return LOCAL_TASK_RUNTIME_READY;
}

/* 判断顶升是否停在已定义的稳定位置。 */
int LocalTaskResume_IsJackStable(int jack_dir)
{
    // 其他数值表示正在动作或状态未知，不能据此恢复取放货。
    return jack_dir == 1 || jack_dir == 2 || jack_dir == 3;
}

/* 根据载货、货位和顶升状态判断取放货是否已完成或可重试。 */
LocalTaskLoadReconcile LocalTaskResume_ReconcileLoad(
    int action_is_pickup, int hasrack, int point_state, int jack_dir)
{
    // 先排除无法解释的传感器和货位状态，再判断具体动作。
    if ((hasrack != 0 && hasrack != 1) ||
        (point_state != 0 && point_state != 2))
        return LOCAL_TASK_LOAD_INCONSISTENT;

    /*
     * PICKUP：车上已有货、A仍有货且顶升为载货位，表示物理取货已完成但
     * A的state尚未提交；空车、A有货且顶升稳定，表示动作尚未完成可重试。
     */
    if (action_is_pickup)
    {
        if (hasrack == 1 && point_state == 2 && jack_dir == 3)
            return LOCAL_TASK_LOAD_COMPLETED;
        if (hasrack == 0 && point_state == 2 &&
            (jack_dir == 1 || jack_dir == 2))
            return LOCAL_TASK_LOAD_RETRY;
        return LOCAL_TASK_LOAD_INCONSISTENT;
    }

    /*
     * DROPOFF：车已空、B仍为空且顶升回空车直行位，表示物理放货已完成但
     * B的state尚未提交；车上仍有货、B为空且顶升稳定，表示可重试放货。
     * 其他组合无法证明现场一致，返回INCONSISTENT，禁止猜测或重复动作。
     */
    if (hasrack == 0 && point_state == 0 && jack_dir == 2)
        return LOCAL_TASK_LOAD_COMPLETED;
    if (hasrack == 1 && point_state == 0 &&
        (jack_dir == 1 || jack_dir == 3))
        return LOCAL_TASK_LOAD_RETRY;
    return LOCAL_TASK_LOAD_INCONSISTENT;
}
