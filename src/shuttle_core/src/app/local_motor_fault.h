/**
 * @file local_motor_fault.h
 * @brief 本地载货行走安全检查与故障停车接口
 *
 * 供主电机控制线程在横行准备和本地动作中止时调用。模块负责停止行走、
 * 记录掉货类故障并向WCS确认，不负责故障复位或任务恢复。
 */

#ifndef LOCAL_MOTOR_FAULT_H
#define LOCAL_MOTOR_FAULT_H

/*
 * 顶升机构到达横行位后核对载货光电。正常返回1；车辆标记载货但前后
 * 光电均未检测到托盘时执行故障停车并返回0。只能由主控制线程调用。
 */
int LocalMotor_CheckCrossLoad(void);

/*
 * 立即停止载货行走并写入掉货故障。horizontal非0停止横向电机，
 * 为0停止纵向电机；随后将任务结果置为失败并向WCS发送确认。
 */
void LocalMotor_FailLoadedMove(int horizontal);

#endif
