#include "../common/typestr.h"
#include "math.h"
#include "string.h"
#include "../driver/can/can_motor.h"
#include "../driver/can/can_drive.h"
#include "motor.h"






//-----------------------------------------------电机基础配置-----------------------------------------------------//

/**
 * **********************
 * @brief 电机速度模式
 * @param speed 速度
 * @param id
 * @return  0 设置成功
 * 			1 设置失败
 * ********************** 
*/
unsigned char motor_jog(int speed,unsigned short id)
{
	unsigned char ret = 0;
#if MOTOR_TYPE == 1
	ret = LS_jog(speed,id);
#elif MOTOR_TYPE == 4
	ret = SH_jog(speed,id);
#endif
	return ret;
}

/**
 * **********************
 * @brief 电机位置模式
 * @param acc 加速度
 * @param dec 减速度
 * @param speed 速度
 * @param add 目标位置
 * @param id
 * @return  0 设置成功
 * 			1 设置失败
 * ********************** 
*/
unsigned char motor_ModeOne(float acc,float dec,float speed,float add,unsigned short id)
{
	unsigned char ret = 0;
#if MOTOR_TYPE == 1
	ret = LS_ModeOne(acc,dec,speed,add,id);
#elif MOTOR_TYPE == 4
	ret = SH_ModeOne(acc,dec,speed,add,id);
#endif
	return ret;
}

/**
 * **********************
 * @brief 电机专用模式二段速
 * @param acc 加速度
 * @param dec 减速度
 * @param speed 速度
 * @param add 目标位置
 * @param id
 * @return  0 设置成功
 * 			1 设置失败
 * ********************** 
*/
unsigned char motor_ModeTwo(float acc,float dec,float speed,float add,unsigned short id)
{
	unsigned char ret = 0;
#if MOTOR_TYPE == 1
	ret = LS_ModeTwo(acc,dec,speed,add,id);
#elif MOTOR_TYPE == 4
	ret = SH_ModeTwo(acc,dec,speed,add,id);
#endif
	return ret;
}


//清编码器值
unsigned char motor_clear_count(unsigned short id)
{
	unsigned char ret = 0;
#if MOTOR_TYPE == 1
	ret = LS_ClearCount(id);
#elif MOTOR_TYPE == 4
	ret = SH_ClearCount(id);
#endif
	return ret;
}


//停止
//enable 0-不带使能停止  -带使能停止
unsigned char motor_stop(unsigned char enable,unsigned short id)
{
	unsigned char ret = 0;
#if MOTOR_TYPE == 1
	if(enable)
	{
		ret = LS_stop(2,id);
	}else
	{
		ret = LS_stop(0,id);
	}

#elif MOTOR_TYPE == 4
	ret = SH_stop(2,id);
#endif
	return ret;
}


//使能
unsigned char motor_enble(unsigned short value,unsigned short id)
{
	unsigned char ret = 0;
#if MOTOR_TYPE == 1
	ret = LS_Enable(value,id);
#elif MOTOR_TYPE == 4
	ret = SH_Enable(value,id);
#endif
	return ret;
}


//设置急停减速度
unsigned char motor_set_stop_dec(unsigned int deceleration, unsigned short id)
{
	unsigned char ret = 0;
#if MOTOR_TYPE == 1
	ret = LS_stop_Dece(deceleration,id);
#elif MOTOR_TYPE == 4
	ret = SH_set_cut_speed(deceleration,id);
#endif
	return ret;
}


//设置加速度 
unsigned char motor_set_acc_speed(unsigned int a_speed,unsigned short id)
{
	unsigned char ret = 0;
#if MOTOR_TYPE == 1
	ret = LS_set_add_speed(a_speed,id);
#elif MOTOR_TYPE == 4
	ret = SH_set_add_speed(a_speed,id);
#endif
	return ret;
}


//设置减速度 
unsigned char motor_set_dec_speed(unsigned int dec_speed,unsigned short id)
{
	unsigned char ret = 0;
#if MOTOR_TYPE == 1
	ret = LS_set_cut_speed(dec_speed,id);
#elif MOTOR_TYPE == 4
	ret = SH_set_cut_speed(dec_speed,id);
#endif
	return ret;
}


//can唤醒 
unsigned char motor_can_wakeup(void)
{
	unsigned char ret = 0;
#if MOTOR_TYPE == 1
	ret = LS_can_wakeup(0);
#elif MOTOR_TYPE == 4
	ret = SH_can_wakeup();
#endif
	return ret;
}