#ifndef _TASK_MODE_H_
#define _TASK_MODE_H_

/* 双通道兼容模式下本地任务监听常开，返回 1。 */
int Task_IsLocalMode(void);

/* 返回本地任务真实执行使能：1 允许真实动作，0 仅规划不动作。 */
int Task_IsLocalExecutionEnabled(void);

#endif
