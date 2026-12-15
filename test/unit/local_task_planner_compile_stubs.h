#ifndef LOCAL_TASK_PLANNER_COMPILE_STUBS_H
#define LOCAL_TASK_PLANNER_COMPILE_STUBS_H

/* 仅供非Linux主机对local_task_planner.c做语法检查，真实构建不包含本文件。 */
#define _TYPESTR_H

#include <pthread.h>
#include <stdint.h>

enum { order_stop = 0 };

typedef struct
{
    unsigned char property;
    unsigned char x;
    unsigned char y;
    unsigned char z;
    unsigned char scan_flag;
    unsigned char commu_timeout;
    uint32_t valid_sequence;
    unsigned char web_buf[8];
    unsigned char web_buf_change;
} scan_data_t;

typedef struct
{
    int Front_thing;
    int Back_thing;
} IO_rec_data_t;

typedef struct
{
    unsigned char TP_target_point[8];
    unsigned char hasrack;
    unsigned char run_begin;
    unsigned char run_mode;
    unsigned char web_mode;
    unsigned char err_total;
    unsigned char run_all_map;
    unsigned char taskResult;
    unsigned char Err_state[48];
    unsigned char palletSensorState;
    unsigned char jack_dir;
} local_task_compile_ram_data_t;

extern local_task_compile_ram_data_t RamData;
extern pthread_mutex_t RamData_mutex;
void Get_Scan_Data(scan_data_t* data);
int Get_IO_Data(IO_rec_data_t* data);
int usleep(unsigned int microseconds);

#endif
