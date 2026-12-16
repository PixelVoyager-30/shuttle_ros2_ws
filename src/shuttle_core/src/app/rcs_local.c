/**
 * @file rcs_local.c
 * @brief 本地任务的RCS协议帧受理（适配 ROS 2 双通道与双色轨迹）
 *
 * 校验本地下发的移动或取放货帧，并在车辆就绪时把动作写入RamData。
 * 受理时将 task_source 设为 SHUTTLE_TASK_SOURCE_SELF（热力图橙线），
 * 且绝不修改 pes_taskNo / pes_taskResult / pes_HeartAck，防止污染 PES 心跳与去重。
 */

#include "rcs_local.h"
#include "rcs.h"
#include "local_execution.h"
#include "../common/fleet_state_reporter.h"
#include "../common/typestr.h"
#include "../driver/can/can_motor.h"
#include "../driver/sensor/scan.h"
#include <string.h>

// 校验并受理一帧本地任务；返回0表示受理或重复帧，1表示拒绝。
unsigned char RcsAcceptLocalFrame(const unsigned char* buf, int len)
{
    HDRecMod task;
    unsigned int distance = 0;
    int required_hasrack, index, valid;
    // Step 1：校验帧格式和任务类型，重复帧直接忽略。
    if (!buf || len != (int)sizeof(task) || buf[0] != 0xcd || buf[1] != 0x20 ||
        (((unsigned int)buf[2] << 8) | buf[3]) != sizeof(task) ||
        buf[len-2] != 0x02 || buf[len-1] != 0xba) return 1;
    memcpy(&task, buf, sizeof(task));
    if (task.seqNo) return 0;
    if (task.taskType < 1 || task.taskType > 6) return 1;
    if (!LocalExecution_TryAdmission()) return 1;
    // Step 2：取得下发占用权，再核对自动模式、停车、载货和起点坐标。
    required_hasrack = task.taskType == 5 ? 0 : task.taskType == 6 ? 1 : !!task.hasrack;
    RevCopyRam((unsigned char*)&task.distance, (unsigned char*)&distance, 4);
    pthread_mutex_lock(&RamData_mutex);
    valid = RamData.run_begin == order_stop && RamData.run_mode == 1 &&
            RamData.web_mode == 1 && !RamData.run_all_map && !RamData.err_total &&
            RamData.hasrack == required_hasrack && RamData.taskNo != task.taskNo &&
            memcmp(RamData.TP_target_point, task.start_point, 3) == 0;
    for (index = 0; index < 6; ++index)
        if (((unsigned char*)RamData.Err_state)[index]) valid = 0;
    // Step 3：受理后写入动作参数；移动和顶升由不同的控制分支执行。
    if (valid) {
        memcpy(RamData.TP_start_id, task.start_point, 3);
        memcpy(RamData.TP_end_id, task.end_point, 3);
        if (task.taskType <= 4) {
            RamData.move_dir = task.taskType;
            if (task.taskType == Run_Z_F || task.taskType == Run_Z_B) {
                float signed_distance = task.taskType == Run_Z_F ? -(float)distance : (float)distance;
#if CHANGE_FRONT_BACK_DIR
                signed_distance = -signed_distance;
#endif
                RamData.z_run_s_commd = signed_distance;
                RamData.Zrun_s_commd_record = signed_distance;
                RamData.run_begin = order_run_front_check1;
            } else {
                float signed_distance = task.taskType == Run_H_L ? (float)distance : -(float)distance;
                RamData.h_run_s_commd = signed_distance;
                RamData.Hrun_s_commd_record = signed_distance;
                RamData.run_begin = order_run_Cross_check1;
            }
            CANsend.flag = 0;
            RamData.trajectory_active = 1;
        } else {
            RamData.jack_pick_put = task.taskType == 5 ? 3 : 4;
            RamData.run_begin = order_jack;
            RamData.trajectory_active = 0;
        }
        // 本地任务标记为车端自主（ROS 2 同层热力图橙线），且不改动 PES 隔离字段。
        RamData.task_source = SHUTTLE_TASK_SOURCE_SELF;
        // 本地移动已校验实际载货状态，不在受理时改写该状态。
        RamData.zhuanwanban = task.zhuanwanban;
        RamData.HeartAck = 1;
        RamData.taskResult = 1;
        RamData.taskNo = task.taskNo;
        LocalExecution_Accept();
    }
    // Step 4：释放互斥锁和下发占用权；移动任务受理后清除旧扫码缓存，确保到点读到新码。
    pthread_mutex_unlock(&RamData_mutex);
    if (valid && task.taskType <= 4) Clear_Scan_Data();
    LocalExecution_EndAdmission();
    return valid ? 0 : 1;
}
