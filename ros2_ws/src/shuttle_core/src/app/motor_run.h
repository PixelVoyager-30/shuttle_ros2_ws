#ifndef __MOTOR_RUN_H__
#define __MOTOR_RUN_H__



// 测试车无直行中限位接近开关，走位置模式(flex_SD*10000)；盛央现场车装有中限位开关时取消注释
// #define straight_sensor 1 //直行位置有接近开关，速度模式走




typedef struct 
{
    unsigned char run_begin;
    unsigned short RunGoZeroTm;			//行走定位时间监控
  	unsigned char run_endTm;			//结束延时
	unsigned char finish_check_sensor;	//行走前检查定位光电
	unsigned char jack_delay;
	unsigned char start_id_check;
	unsigned char enable_state;
	unsigned char jack_break_tm;
	unsigned char first_into_location;
	unsigned char run_zero_t;
	unsigned char location_scan_tim;
	unsigned char take_over_time;
	unsigned char check_pallect_tm;
	unsigned char ElevatorDelay; //提升机检测
	unsigned char run_zero_times; 
	float hrun_len;
	float hrun_tmp;
	float hrun_v;
	float zrun_len;
	float zrun_tmp;
	float zrun_v;
	float z_run_s_commd;
	float h_run_s_commd;

	unsigned char P_count;
	unsigned char jack_timeout;
	
	unsigned short HeartTm;
    
    
}motor_run_t; 

extern motor_run_t motor_run;

void Run_AllMotor(void);

//直行
void motor_runZ(void);
void Motor_RunZ_location(unsigned char mode);
void Motor_RunZ_stop(void);
void Motor_RunZ_Low(unsigned char dir);

//横行
void motor_run_H(void);
void Motor_RunH_location(unsigned char mode);
void Motor_RunH_stop(void);
void Motor_RunH_Low(unsigned char dir);

//举升
unsigned char motor_jacking_front(unsigned char num);
unsigned char motor_jacking_cross(void);
unsigned char motor_jacking_put(void);
unsigned char motor_jacking_init(void);
void motor_jacking_stop(void);
void motor_jacking_go_up(void);
void jack_task(void);
void Calc_Speed(void);
void Safty_Check(void);




#endif
