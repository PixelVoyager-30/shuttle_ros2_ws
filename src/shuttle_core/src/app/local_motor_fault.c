/**
 * @file local_motor_fault.c
 * @brief 本地载货行走安全检查与故障停车
 *
 * 将托盘光电丢失或本地动作中止统一收敛为安全停车：先停止对应行走电机，
 * 再更新车辆故障/任务状态并通知WCS。故障清除仍由既有车辆控制流程负责。
 */

#include "local_motor_fault.h"

#include <pthread.h>

#include "motor_run.h"
#include "wcs.h"
#include "../common/typestr.h"
#include "../common/log.h"

/* 载货行走异常时停车、写入车辆故障状态，并通知WCS。 */
void LocalMotor_FailLoadedMove(int horizontal)
{
    // Step 1：先停止对应方向的物理行走，阻止故障继续扩大。
    motor_run.run_begin = order_stop;
    if (horizontal) Motor_RunH_stop();
    else Motor_RunZ_stop();

    // Step 2：在锁内统一发布车辆故障和任务失败状态。
    pthread_mutex_lock(&RamData_mutex);
    Err_rackFalling = 1;
    RamData.err_total = 1;
    RamData.taskResult = 0x03;
    RamData.palletSensorState = 3;
    RamData.run_begin = order_stop;
    RamData.trajectory_active = 0;
    pthread_mutex_unlock(&RamData_mutex);

    // Step 3：锁外记录现场光电并通知WCS，避免外部调用占用状态锁。
    LOG_ERROR("[motor_run] 载货检测/状态异常，停止%s行走: Front_thing=%u, Back_thing=%u",
              horizontal ? "横向" : "纵向", (unsigned int)g_IO.Front_thing,
              (unsigned int)g_IO.Back_thing);
    WCS_Ack(1);
}

/* 横向载货行走时核对托盘光电；检测不到托盘则故障停车。 */
int LocalMotor_CheckCrossLoad(void)
{
    int loaded, detected;

    // 锁内读取载货状态和前后光电当前值，并同步可上报的托盘位置状态。
    pthread_mutex_lock(&RamData_mutex);
    loaded = RamData.hasrack;
    detected = g_IO.Front_thing == 1 || g_IO.Back_thing == 1;
    if (loaded && detected)
        RamData.palletSensorState = g_IO.Front_thing == 1 ?
            (g_IO.Back_thing == 1 ? 0 : 1) : 2;
    pthread_mutex_unlock(&RamData_mutex);

    // 故障停车包含电机和WCS操作，必须在释放RamData锁后执行。
    if (loaded && !detected) {
        LocalMotor_FailLoadedMove(1);
        return 0;
    }
    return 1;
}
