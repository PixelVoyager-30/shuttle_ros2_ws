/**
 * @file local_execution.c
 * @brief 本地任务执行互斥控制与动作序号管理
 *
 * 使用同一把互斥锁和条件变量协调三类短时操作：50ms 主控制周期、规划线程读取状态、
 * 本地任务下发。锁内只更新标志位和动作序号，不做电机、文件或网络 I/O。
 */

#include "local_execution.h"

#include <pthread.h>

// 所有字段均由mutex保护；admission_active同时作为同线程嵌套计数。
static pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t changed = PTHREAD_COND_INITIALIZER;
static int control_active, admission_active, abort_pending, observers;
static pthread_t control_owner;
static pthread_t admission_owner;
static uint64_t generation, last_accepted_generation;

// 控制线程进入一个车辆控制周期；等待其他线程完成观察或任务下发。
void LocalExecution_BeginControlCycle(void)
{
    pthread_mutex_lock(&mutex);
    // 控制周期开始前，等待任务下发和状态观察全部结束。
    while (admission_active || observers) pthread_cond_wait(&changed, &mutex);
    control_active = 1;
    control_owner = pthread_self();
    pthread_mutex_unlock(&mutex);
}
// 获取状态读取占用，避免与主控线程的控制周期或任务下发同时修改数据。
void LocalExecution_BeginObservation(void)
{
    pthread_mutex_lock(&mutex);
    // 主控线程可在自己的控制周期内直接读取，其他线程必须等主控本拍结束。
    while (admission_active ||
           (control_active && !pthread_equal(control_owner, pthread_self())))
        pthread_cond_wait(&changed, &mutex);
    ++observers;
    pthread_mutex_unlock(&mutex);
}
// 结束状态读取占用，并唤醒正在等待的其他线程。
void LocalExecution_EndObservation(void)
{
    pthread_mutex_lock(&mutex);
    --observers;
    // 占用状态变化后通知所有等待中的线程重新检查条件。
    pthread_cond_broadcast(&changed);
    pthread_mutex_unlock(&mutex);
}
// 结束当前控制周期，允许等待中的任务下发或状态读取继续。
void LocalExecution_EndControlCycle(void)
{
    pthread_mutex_lock(&mutex);
    control_active = 0;
    pthread_cond_broadcast(&changed);
    pthread_mutex_unlock(&mutex);
}
// 尝试取得任务下发占用；当前忙碌或条件不满足时立即返回 0。
int LocalExecution_TryAdmission(void)
{
    int allowed;
    pthread_mutex_lock(&mutex);
    // 同一个线程的嵌套调用允许重入，并通过计数保证成对释放。
    if (admission_active && pthread_equal(admission_owner, pthread_self())) {
        ++admission_active;
        pthread_mutex_unlock(&mutex);
        return 1;
    }
    // 正在读状态、已有下发进行中、存在待处理中止或其他线程正在跑控制周期时，拒绝下发。
    allowed = !admission_active && !observers && !abort_pending &&
              (!control_active || pthread_equal(control_owner, pthread_self()));
    if (allowed) { admission_active = 1; admission_owner = pthread_self(); }
    pthread_mutex_unlock(&mutex);
    return allowed;
}
// 释放一次任务下发占用；同线程嵌套进入时需要逐次释放。
void LocalExecution_EndAdmission(void)
{
    pthread_mutex_lock(&mutex);
    --admission_active;
    pthread_cond_broadcast(&changed);
    pthread_mutex_unlock(&mutex);
}
// 记录底盘已受理的新动作，并返回本次新分配的非零动作序号。
uint64_t LocalExecution_Accept(void)
{
    uint64_t result;
    pthread_mutex_lock(&mutex);
    // 每次受理都递增动作序号；跳过 0，将 0 保留为“无有效动作”。
    if (++generation == 0) ++generation;
    // 新动作已经开始，之前残留的中止请求不再有效。
    abort_pending = 0;
    result = generation;
    last_accepted_generation = result;
    pthread_mutex_unlock(&mutex);
    return result;
}
// 读取当前动作序号，供调用方判断回调结果是否仍属于本次动作。
uint64_t LocalExecution_Generation(void)
{
    uint64_t result;
    pthread_mutex_lock(&mutex);
    result = generation;
    pthread_mutex_unlock(&mutex);
    return result;
}
// 读取最近一次成功受理的动作序号。
uint64_t LocalExecution_LastAcceptedGeneration(void)
{
    uint64_t result;
    pthread_mutex_lock(&mutex);
    result = last_accepted_generation;
    pthread_mutex_unlock(&mutex);
    return result;
}
// 废弃当前动作序号，让旧动作的返回结果和旧中止请求全部失效。
void LocalExecution_Invalidate(void)
{
    pthread_mutex_lock(&mutex);
    // 递增序号，使旧线程手里保存的动作序号与当前不再匹配。
    if (++generation == 0) ++generation;
    abort_pending = 0;
    pthread_mutex_unlock(&mutex);
}
// 仅为当前正在执行的动作序号登记一次中止请求；过期序号直接拒绝。
int LocalExecution_RequestAbort(uint64_t expected)
{
    int accepted;
    pthread_mutex_lock(&mutex);
    // 核对序号一致才置位中止，防止延迟到达的中止请求误停后面的新动作。
    accepted = expected != 0 && expected == generation;
    if (accepted) abort_pending = 1;
    pthread_mutex_unlock(&mutex);
    return accepted;
}
// 主控制线程读取并清零中止标志，保证同一中止请求只执行一次。
int LocalExecution_TakeAbort(void)
{
    int result;
    pthread_mutex_lock(&mutex);
    // 读出后立刻清零，避免后续控制周期重复触发故障停车。
    result = abort_pending;
    abort_pending = 0;
    pthread_mutex_unlock(&mutex);
    return result;
}
