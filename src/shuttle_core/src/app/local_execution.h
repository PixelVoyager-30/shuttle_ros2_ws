/**
 * @file local_execution.h
 * @brief 本地任务执行并发与动作代次管理接口
 *
 * 在主控制循环、规划线程状态观察和本地RCS任务下发之间建立短时互斥边界，
 * 并维护动作代次及一次性中止请求。模块不执行电机动作，也不保存业务任务。
 */

#ifndef LOCAL_EXECUTION_H
#define LOCAL_EXECUTION_H

#include <stdint.h>

/* 主控制线程在每个50ms控制周期首尾调用，避免任务下发与状态更新交叉。 */
void LocalExecution_BeginControlCycle(void);
void LocalExecution_EndControlCycle(void);

/* 规划线程读取车辆当前状态或同步扫码坐标时使用；观察期间禁止任务下发。 */
void LocalExecution_BeginObservation(void);
void LocalExecution_EndObservation(void);

/*
 * 尝试取得本地任务下发权。成功返回1，忙碌或存在待处理中止时返回0。
 * 同一线程允许嵌套取得，下发结束后每次成功调用都必须对应一次释放。
 */
int LocalExecution_TryAdmission(void);
void LocalExecution_EndAdmission(void);

/* 标记一个动作已被车辆接受，生成新的非零动作代次并返回该代次。 */
uint64_t LocalExecution_Accept(void);

/* 返回当前动作代次以及最近一次成功下发产生的动作代次。 */
uint64_t LocalExecution_Generation(void);
uint64_t LocalExecution_LastAcceptedGeneration(void);

/* 复位或清错时使旧动作代次失效，同时清除尚未消费的中止请求。 */
void LocalExecution_Invalidate(void);

/*
 * 为指定动作代次登记一次中止。仅当前非零代次可接受；控制线程通过
 * TakeAbort消费并清除请求，保证同一中止只处理一次。
 */
int LocalExecution_RequestAbort(uint64_t generation);
int LocalExecution_TakeAbort(void);

#endif
