/**
 * @file local_execution.h
 * @brief 本地任务执行互斥控制与动作序号管理接口
 *
 * 在主控制循环、规划线程状态读取和本地任务下发之间做短时互斥，
 * 避免状态读到一半就被改写；同时为每次动作分配递增序号并支持一次性中止。
 * 本模块不直接控电机，也不保存业务单据。
 */

#ifndef LOCAL_EXECUTION_H
#define LOCAL_EXECUTION_H

#include <stdint.h>

// 主控制线程在每个50ms控制周期首尾调用，避免任务下发与状态更新交叉。
void LocalExecution_BeginControlCycle(void);
void LocalExecution_EndControlCycle(void);

// 规划线程读取车辆当前状态或同步扫码坐标时使用；观察期间禁止任务下发。
void LocalExecution_BeginObservation(void);
void LocalExecution_EndObservation(void);

// 尝试取得本地任务下发权。成功返回1，忙碌或存在待处理中止时返回0。
// 同一线程允许嵌套取得，下发结束后每次成功调用都必须对应一次释放。
int LocalExecution_TryAdmission(void);
void LocalExecution_EndAdmission(void);

// 标记新动作已被底盘受理，生成新的非零递增动作序号并返回。
uint64_t LocalExecution_Accept(void);

// 返回当前动作序号，以及最近一次成功下发生成的动作序号。
uint64_t LocalExecution_Generation(void);
uint64_t LocalExecution_LastAcceptedGeneration(void);

// 复位或清错时让旧动作序号失效，同时清除尚未处理的中止请求。
void LocalExecution_Invalidate(void);

// 为指定动作序号登记一次中止请求。只有与当前非零序号匹配时才受理；
// 控制线程通过 TakeAbort 读取后立即清零，保证同一中止只触发一次。
int LocalExecution_RequestAbort(uint64_t generation);
int LocalExecution_TakeAbort(void);

#endif
