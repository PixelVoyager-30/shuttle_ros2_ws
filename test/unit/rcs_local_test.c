#include <assert.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#define _TYPESTR_H
#define _CAN_MOTOR_H
#define _SCAN_H
enum { order_stop=0, order_run_front_check1=1, order_jack=7, order_run_Cross_check1=9 };
static struct {
    unsigned char run_begin, run_mode, web_mode, run_all_map, err_total, hasrack, taskNo;
    unsigned char TP_target_point[3], TP_start_id[3], TP_end_id[3], Err_state[48];
    unsigned char move_dir, jack_pick_put, zhuanwanban, HeartAck, taskResult;
    unsigned char pes_taskNo, pes_taskResult, pes_HeartAck;
    unsigned char task_source, trajectory_active;
    float z_run_s_commd, Zrun_s_commd_record, h_run_s_commd, Hrun_s_commd_record;
} RamData;
static struct { int flag; } CANsend;
static pthread_mutex_t RamData_mutex = PTHREAD_MUTEX_INITIALIZER;
static int scans_cleared;
static void Clear_Scan_Data(void) { ++scans_cleared; }
static void RevCopyRam(unsigned char* from,unsigned char* to,int length) {
    for(int i=0;i<length;++i) to[i]=from[length-i-1];
}
#include "../../src/shuttle_core/src/app/rcs_local.c"

static HDRecMod Frame(int type)
{
    HDRecMod task={0};
    unsigned short length=sizeof(task);
    unsigned int distance=1000;
    task.firstFrame=0x20cd;
    RevCopyRam((unsigned char*)&length,(unsigned char*)&task.length,2);
    RevCopyRam((unsigned char*)&distance,(unsigned char*)&task.distance,4);
    task.taskNo=2; task.taskType=type;
    task.start_point[0]=task.start_point[1]=task.start_point[2]=1;
    memcpy(task.end_point,task.start_point,3);
    task.endFrame[0]=2; task.endFrame[1]=0xba;
    return task;
}
static void Ready(void)
{
    memset(&RamData,0,sizeof(RamData));
    RamData.run_mode=RamData.web_mode=1;
    RamData.pes_taskNo=99;
    RamData.pes_taskResult=0;
    RamData.pes_HeartAck=0;
    memset(RamData.TP_target_point,1,3);
    scans_cleared=0;
}
static void* RejectDuringControl(void* unused)
{
    HDRecMod task=Frame(1); (void)unused;
    assert(RcsAcceptLocalFrame((unsigned char*)&task,sizeof(task))==1);
    return NULL;
}
int main(void)
{
    HDRecMod task;
    pthread_t dispatch;
    Ready();
    LocalExecution_BeginControlCycle();
    assert(pthread_create(&dispatch,NULL,RejectDuringControl,NULL)==0);
    pthread_join(dispatch,NULL);
    assert(RamData.run_begin==order_stop && RamData.taskResult==0);
    LocalExecution_EndControlCycle();
    for (int type=1;type<=6;++type) {
        Ready(); task=Frame(type);
        if (type==6) RamData.hasrack=1;
        unsigned char load_before=RamData.hasrack;
        assert(RcsAcceptLocalFrame((unsigned char*)&task,sizeof(task))==0);
        assert(RamData.taskResult==1 && RamData.taskNo==2 && RamData.hasrack==load_before);
        /* 验证 ROS 2 橙线来源与轨迹开关 */
        assert(RamData.task_source == SHUTTLE_TASK_SOURCE_SELF);
        assert(RamData.trajectory_active == (type <= 4 ? 1 : 0));
        /* 验证 PES 隔离字段不受本地任务污染 */
        assert(RamData.pes_taskNo == 99 && RamData.pes_taskResult == 0 && RamData.pes_HeartAck == 0);
        assert(RamData.run_begin==(type>=5 ? order_jack : type<=2 ? order_run_front_check1 : order_run_Cross_check1));
        assert(scans_cleared==(type<=4));
        assert(RcsAcceptLocalFrame((unsigned char*)&task,sizeof(task))==1);
        assert(RamData.taskResult==1); /* rejection cannot corrupt active result */
    }
    Ready(); task=Frame(1); RamData.Err_state[2]=4;
    assert(RcsAcceptLocalFrame((unsigned char*)&task,sizeof(task))==1 && scans_cleared==0);
    Ready(); task.hasrack=1;
    assert(RcsAcceptLocalFrame((unsigned char*)&task,sizeof(task))==1 && RamData.hasrack==0);
    Ready(); task=Frame(1); task.start_point[0]=3;
    assert(RcsAcceptLocalFrame((unsigned char*)&task,sizeof(task))==1 && RamData.taskResult==0);
    puts("rcs_local_test: PASS");
    return 0;
}
