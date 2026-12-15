/**
 * @file local_execution.c
 * @brief 本地任务执行并发与动作代次管理
 *
 * 使用同一组互斥量和条件变量协调三类短时租约：主控制周期、规划器观察、
 * 本地任务下发。锁只保护租约和动作代次，不跨越电机、文件或网络I/O。
 */

#include "local_execution.h"

#include <pthread.h>

/* 所有字段均由mutex保护；admission_active同时作为同线程嵌套计数。 */
static pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t changed = PTHREAD_COND_INITIALIZER;
static int control_active, admission_active, abort_pending, observers;
static pthread_t control_owner;
static pthread_t admission_owner;
static uint64_t generation, last_accepted_generation;

/* 控制线程进入一个车辆控制周期；等待其他线程完成观察或任务下发。 */
void LocalExecution_BeginControlCycle(void)
{
    pthread_mutex_lock(&mutex);
    // 控制周期开始前，等待任务下发和状态观察全部结束。
    while (admission_active || observers) pthread_cond_wait(&changed, &mutex);
    control_active = 1;
    control_owner = pthread_self();
    pthread_mutex_unlock(&mutex);
}
/* 获取车辆状态观察租约，避免与其他线程的控制周期或任务下发重叠。 */
void LocalExecution_BeginObservation(void)
{
    pthread_mutex_lock(&mutex);
    // 控制线程可在自己的周期内观察，其他线程必须等待控制周期结束。
    while (admission_active ||
           (control_active && !pthread_equal(control_owner, pthread_self())))
        pthread_cond_wait(&changed, &mutex);
    ++observers;
    pthread_mutex_unlock(&mutex);
}
/* 释放一次车辆状态观察租约，并唤醒等待的线程。 */
void LocalExecution_EndObservation(void)
{
    pthread_mutex_lock(&mutex);
    --observers;
    // 租约状态变化后唤醒所有等待不同准入条件的线程。
    pthread_cond_broadcast(&changed);
    pthread_mutex_unlock(&mutex);
}
/* 结束当前控制周期，允许等待中的任务下发或状态观察继续。 */
void LocalExecution_EndControlCycle(void)
{
    pthread_mutex_lock(&mutex);
    control_active = 0;
    pthread_cond_broadcast(&changed);
    pthread_mutex_unlock(&mutex);
}
/* 尝试取得任务下发租约；不满足准入条件时立即返回0。 */
int LocalExecution_TryAdmission(void)
{
    int allowed;
    pthread_mutex_lock(&mutex);
    // 同一任务下发链允许嵌套进入，并用计数保证成对释放。
    if (admission_active && pthread_equal(admission_owner, pthread_self())) {
        ++admission_active;
        pthread_mutex_unlock(&mutex);
        return 1;
    }
    // 状态观察、其他下发、待处理中止或其他线程的控制周期都会阻止新任务。
    allowed = !admission_active && !observers && !abort_pending &&
              (!control_active || pthread_equal(control_owner, pthread_self()));
    if (allowed) { admission_active = 1; admission_owner = pthread_self(); }
    pthread_mutex_unlock(&mutex);
    return allowed;
}
/* 释放一次任务下发租约；同线程嵌套下发需要逐次释放。 */
void LocalExecution_EndAdmission(void)
{
    pthread_mutex_lock(&mutex);
    --admission_active;
    pthread_cond_broadcast(&changed);
    pthread_mutex_unlock(&mutex);
}
/* 记录车辆已受理的新动作，并返回该动作的代次。 */
uint64_t LocalExecution_Accept(void)
{
    uint64_t result;
    pthread_mutex_lock(&mutex);
    // 每次成功受理都开启新代次；0保留为“无有效动作”的哨兵值。
    if (++generation == 0) ++generation;
    // 新动作受理后，旧代次遗留的中止请求不再有效。
    abort_pending = 0;
    result = generation;
    last_accepted_generation = result;
    pthread_mutex_unlock(&mutex);
    return result;
}
/* 读取当前动作代次，供异步结果判断是否仍属于当前动作。 */
uint64_t LocalExecution_Generation(void)
{
    uint64_t result;
    pthread_mutex_lock(&mutex);
    result = generation;
    pthread_mutex_unlock(&mutex);
    return result;
}
/* 读取最近一次已受理动作的代次。 */
uint64_t LocalExecution_LastAcceptedGeneration(void)
{
    uint64_t result;
    pthread_mutex_lock(&mutex);
    result = last_accepted_generation;
    pthread_mutex_unlock(&mutex);
    return result;
}
/* 废弃当前动作代次，使旧动作结果和旧中止请求失效。 */
void LocalExecution_Invalidate(void)
{
    pthread_mutex_lock(&mutex);
    // 推进代次，使异步持有的旧动作结果和旧中止请求全部失配。
    if (++generation == 0) ++generation;
    abort_pending = 0;
    pthread_mutex_unlock(&mutex);
}
/* 仅为当前代次登记一次中止请求；旧代次请求直接拒绝。 */
int LocalExecution_RequestAbort(uint64_t expected)
{
    int accepted;
    pthread_mutex_lock(&mutex);
    // 只允许中止当前动作，防止迟到请求误停后续新动作。
    accepted = expected != 0 && expected == generation;
    if (accepted) abort_pending = 1;
    pthread_mutex_unlock(&mutex);
    return accepted;
}
/* 主控制线程读取并清除中止请求，确保同一请求只处理一次。 */
int LocalExecution_TakeAbort(void)
{
    int result;
    pthread_mutex_lock(&mutex);
    // 中止标志采用读取即清除语义，保证主控制线程只处理一次。
    result = abort_pending;
    abort_pending = 0;
    pthread_mutex_unlock(&mutex);
    return result;
}
