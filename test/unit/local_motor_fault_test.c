#include <assert.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#define _TYPESTR_H
#ifndef LOG_DISABLE
#define LOG_DISABLE
#endif
enum { order_stop = 0 };
typedef struct { unsigned char Bit0:1, Bit1:1, Bit2:1, Bit3:1, Bit4:1, Bit5:1, Bit6:1, Bit7:1; } bits;
static struct { unsigned char run_begin, hasrack, err_total, taskResult, palletSensorState, trajectory_active; bits Err_state[48]; } RamData;
static struct { int Front_thing, Back_thing; } g_IO;
static pthread_mutex_t RamData_mutex = PTHREAD_MUTEX_INITIALIZER;
#define Err_rackFalling RamData.Err_state[2].Bit2
#include "../../src/shuttle_core/src/app/local_motor_fault.c"
motor_run_t motor_run;
static int h_stops, z_stops, failures;
void Motor_RunH_stop(void) { assert(pthread_mutex_trylock(&RamData_mutex)==0); pthread_mutex_unlock(&RamData_mutex); ++h_stops; }
void Motor_RunZ_stop(void) { ++z_stops; }
void WCS_Ack(unsigned char result) { assert(result == 1); ++failures; }
int main(void)
{
    for (int load=0; load<2; ++load) for(int front=0; front<2; ++front) for(int back=0; back<2; ++back) {
        memset(&RamData,0,sizeof(RamData));
        RamData.hasrack=load; RamData.run_begin=9; RamData.taskResult=1;
        motor_run.run_begin=9;
        g_IO.Front_thing=front; g_IO.Back_thing=back;
        h_stops=z_stops=failures=0;
        int failed=load && !front && !back;
        assert(LocalMotor_CheckCrossLoad() == !failed);
        assert(RamData.hasrack == load);
        assert(h_stops == failed && z_stops == 0 && failures == failed);
        if (failed) {
            assert(Err_rackFalling && RamData.err_total && RamData.taskResult==3);
            assert(RamData.run_begin==order_stop && motor_run.run_begin==order_stop);
        } else assert(RamData.taskResult==1 && RamData.run_begin==9);
    }
    puts("local_motor_fault_test: PASS");
    return 0;
}
