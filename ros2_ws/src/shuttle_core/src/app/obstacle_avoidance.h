#ifndef _AVOID_OBSTACLE_H
#define _AVOID_OBSTACLE_H

#include "../common/typestr.h"
#include "../app/task.h"

typedef struct {
	// unsigned char rx_buf[20];
	// unsigned char tx_buf[20];
	// unsigned char rx_len;
	// unsigned char tx_len;
	unsigned char obstacle_state;  //避障状态  0:准备避障  1:避障中  2:避障结束
	unsigned char rx_state;
    unsigned char ask_times;
	unsigned char flag;
	unsigned char dir;	//避障方向
    unsigned char first_run_flag; //初次行走
    unsigned char rx_success;
	unsigned short dist_mm;
    float Zrun_temp_old;
    unsigned int cnt1;
    unsigned int cnt2;
    unsigned char cross_F_B;    //横行查询前后雷达标志 1-查询上雷达 2-查询下雷达
    unsigned short show_cnt;
    unsigned short contine_run_time;
}avoid_obstacle_t;
extern avoid_obstacle_t avoid_obstacle;

enum{
	TF_front= 3,			//前雷达
	TF_back,				//后雷达
	TF_left_F,				//左雷达
	TF_left_B,				//左雷达
	TF_right_F,				//右雷达
	TF_right_B,				//右雷达
};

extern avoid_obstacle_t avoid_obstacle;
unsigned char avoid_obstacle_run(void);



#endif