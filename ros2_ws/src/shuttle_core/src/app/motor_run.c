
#include <fcntl.h>
#include <unistd.h>
#include "../middleware/motor.h"
#include "../driver/io/io_rec.h"
#include "../driver/can/can_motor.h"
#include "../driver/can/can_drive.h"
#include "../driver/sensor/get_obstacle_dis.h"
#include "../driver/web/web_data.h"
#include "../app/web_control.h"
#include "../app/Parameter_Set.h"
#include "../common/typestr.h"
#include "../driver/sensor/scan.h"
#include "math.h" 
#include "wcs.h"
#include "motor_run.h"
#include "obstacle_avoidance.h"
//#include "../driver/camera/camera_udp.h"
#include "../driver/sensor/get_obstacle_dis.h"
#include "../app/rssi_collector.h"
#include "../app/position_data_store.h"
#include "../app/local_execution.h"
#include "../app/local_motor_fault.h"
#include "../common/fleet_state_reporter.h"
#include "../common/log.h"

//#define DEGUG_PRINTF


motor_run_t motor_run; 

//50ms计算一次速度
void Calc_Speed(void)
{
    motor_run.hrun_len=fabs(g_can_data.Hrun)-fabs(motor_run.hrun_tmp);				
    motor_run.hrun_tmp=g_can_data.Hrun;
    motor_run.hrun_v=motor_run.hrun_len/1000/0.05f;// m/s  

    motor_run.zrun_len=fabs(g_can_data.Zrun)-fabs(motor_run.zrun_tmp);				
    motor_run.zrun_tmp=g_can_data.Zrun;
    motor_run.zrun_v=motor_run.zrun_len/1000/0.05f;// m/s 

	pthread_mutex_lock(&Scan_mutex2);
	scan.record_hrun_v = motor_run.hrun_v;
	scan.record_zrun_v = motor_run.zrun_v;
	pthread_mutex_unlock(&Scan_mutex2);

}


//托盘倾斜掉落检测（对齐 shuttle-本地任务-vis：不因空车手动 jack_dir==3 误报）
static void Rack_Falling_Check(void)     
{
	if((RamData.jack_pick_put == 3) || (RamData.hasrack && (RamData.jack_pick_put != 4))) //取货任务后或载货状态下
	{
		switch(RamData.palletSensorState)
		{
            case 0: //检测两个光电
            {
 				if((g_IO.Back_thing != 1) || (g_IO.Front_thing != 1))  //探货光电有一个未检测到-托盘倾斜    2个都未检测到-托盘掉落
				{
					if(++motor_run.check_pallect_tm > 10){ //延时防抖 50ms*10=500ms	
						motor_run.check_pallect_tm = 0;
						Err_rackFalling = 1;
						
						// if((g_web_data.Sforward != 1) && (g_web_data.Sback != 1) && (g_web_data.Cleft != 1) && (g_web_data.Cright != 1)) //非手动控制，手动控制时可恢复行走功能WebCtl.Sback != 1) && (WebCtl.Cleft != 1) && (WebCtl.Cright != 1)) //非手动控制，手动控制时可恢复行走功能
						if(RamData.run_begin != order_no1)
						{ 
							LOG_INFO("托盘倾斜掉落检测-进入了motor_stop, RamData.run_begin=%d",RamData.run_begin);
							motor_stop(2,ZrunID);
							CANsend.flag = 0;				
						}		
						if(RamData.run_begin != order_no1)
						{
							RamData.run_begin = order_stop;
						}
					}
				}else
				{
					motor_run.check_pallect_tm = 0;
				}               
                break;
            }                        

			case 1: //只触发前托盘检测光电
			{
				if(g_IO.Front_thing != 1)  
				{
					if(++motor_run.check_pallect_tm > 10){ //延时防抖 50ms*5=250ms	
						motor_run.check_pallect_tm = 0;
						Err_rackFalling = 1;
						// if((g_web_data.Sforward != 1) && (g_web_data.Sback != 1) && (g_web_data.Cleft != 1) && (g_web_data.Cright != 1)) //非手动控制，手动控制时可恢复行走功能WebCtl.Sback != 1) && (WebCtl.Cleft != 1) && (WebCtl.Cright != 1)) //非手动控制，手动控制时可恢复行走功能
						if(RamData.run_begin != order_no1)
						{ 
							LOG_INFO("托盘倾斜掉落检测-进入了motor_stop, RamData.run_begin=%d",RamData.run_begin);
							motor_stop(2,ZrunID);
							CANsend.flag = 0;				
						}		
						if(RamData.run_begin != order_no1)
						{
							RamData.run_begin = order_stop;
						}		
					}
				}else
				{
					motor_run.check_pallect_tm = 0;
				}				
				break;
			}
			
			case 2: //只触发后
			{
				if(g_IO.Back_thing != 1)  //探货光电有一个未检测到-托盘倾斜    2个都未检测到-托盘掉落
				{
					if(++motor_run.check_pallect_tm > 10){ //延时防抖 50ms*10=500ms	
						motor_run.check_pallect_tm = 0;
						Err_rackFalling = 1;
						// if((g_web_data.Sforward != 1) && (g_web_data.Sback != 1) && (g_web_data.Cleft != 1) && (g_web_data.Cright != 1)) //非手动控制，手动控制时可恢复行走功能WebCtl.Sback != 1) && (WebCtl.Cleft != 1) && (WebCtl.Cright != 1)) //非手动控制，手动控制时可恢复行走功能
						// if((g_web_data.Sforward != 1) && (g_web_data.Sback != 1) && (g_web_data.Cleft != 1) && (g_web_data.Cright != 1)) //非手动控制，手动控制时可恢复行走功能WebCtl.Sback != 1) && (WebCtl.Cleft != 1) && (WebCtl.Cright != 1)) //非手动控制，手动控制时可恢复行走功能
						if(RamData.run_begin != order_no1)
						{ 
							LOG_INFO("托盘倾斜掉落检测-进入了motor_stop, RamData.run_begin=%d",RamData.run_begin);
							motor_stop(2,ZrunID);
							CANsend.flag = 0;				
						}		
						if(RamData.run_begin != order_no1)
						{
							RamData.run_begin = order_stop;
						}
			
					}
				}else
				{
					motor_run.check_pallect_tm = 0;
				}
				break;
			}			
			
			default:
				break;
		}
		
	}else{ //放货后清取货期间的抖动延时
		motor_run.check_pallect_tm = 0;
	}

}

unsigned short set_mode_cnt = 0;
static void Check_Stop_Zrun_Value(void)
{
    static unsigned char stop_time = 0;
    if(RamData.run_begin == order_stop)
    {
        if(RamData.web_mode == 1) //处于停止状态10s后，检测到自动、速度小于点动速度，编码器有值，停止并报警
        {            
            if(++stop_time > 200)
            {
                stop_time = 0;
                if(fabs(motor_run.hrun_v) < 0.2f)
                {
                    if(fabs(g_can_data.Hrun) > 10)
                    {
                        Err_commH = 1;                                                
                        if(set_mode_cnt<10)
                        {
                            set_mode_cnt++;
                            LS_set_mode(ZrunID); //切模式，发停止
                            Motor_RunH_stop();
                        }
                    }
                }
            }
        }else  //手动
        {
            stop_time = 0;
            if((fabs(motor_run.hrun_v) < 0.05f) && (set_mode_cnt<10)) 
            {
                LS_set_mode(ZrunID);
                Motor_RunH_stop();             
                set_mode_cnt++;           
            }
        }
    }else
    {
        set_mode_cnt = 0;
        stop_time = 0;
    }

}

/**
*@breaf 驾转弯板检测
*       定位板和货架间空隙距离173mm,编码器值在50-120间前光电应该为未触发状态，若为触发状态则异常
*                                  编码器值在186-256（50+定位板长度136）间后光电应该为未触发状态，若为触发状态则异常
*/
unsigned char Check_Rever_Err(void)
{
	if(motor_run.run_begin == order_run_front)
	{
		if(RamData.z_run_s_commd > 0 ) //向前走
		{ 
			if(g_can_data.Zrun >= 50 && g_can_data.Zrun <= 120)//
			{
#if CHANGE_FRONT_BACK_DIR  
				if(g_IO.StraightPostion2 != postion_touch_off)
				{			
					return 1;
				}                
#else             
				if(g_IO.StraightPostion1 != postion_touch_off)
				{			
					return 1;
				}
#endif                
			}
			//50+136定位板长度
			if(g_can_data.Zrun >= 186 && g_can_data.Zrun <= 256)//直行夹轨检测范围后  186-256>= 186 && CANS.Zrun <= 256)//直行夹轨检测范围后  186-256
			{
//				if(StraightPostion1 != postion_touch_off  && StraightPostion2 != postion_touch_off )
#if CHANGE_FRONT_BACK_DIR  
                if(StraightPostion1 != postion_touch_off )
				{			
					return 1;
				}
#else                
                if(g_IO.StraightPostion2 != postion_touch_off )
				{			
					return 1;
				}
#endif                
			}	
		}else //向后走
        {	
			if(g_can_data.Zrun <=  -50 && g_can_data.Zrun >=  -120)
			{
#if CHANGE_FRONT_BACK_DIR  
				if(g_IO.StraightPostion1 != postion_touch_off)
				{			
					return 1;
				}                
#else             
				if(g_IO.StraightPostion2 != postion_touch_off)
				{			
					return 1;
				}
#endif                 
                	
			}
			
			if(g_can_data.Zrun <= -186 && g_can_data.Zrun >= -256)
			{
//				if(StraightPostion1 != postion_touch_off  && StraightPostion2 != postion_touch_off )
#if CHANGE_FRONT_BACK_DIR  
                if(g_IO.StraightPostion2 != postion_touch_off )
				{			
					return 1;
				}
#else                
                if(g_IO.StraightPostion1 != postion_touch_off )
				{			
					return 1;
				}
#endif 
			}	
		}
	}
	if(motor_run.run_begin == order_run_Cross)
	{
		if(RamData.h_run_s_commd >0 )
		{
		
			if(g_can_data.Hrun >= 50 && g_can_data.Hrun <= 120)//横行架轨检测范围左  50-120
			{
				if(g_IO.CrossRight != postion_touch_off)
				{			
					return 1;
				}	
			}
	
			if(g_can_data.Hrun >= 186 && g_can_data.Hrun <= 256)//横行架轨检测范围右  186-256
			{
//				if(CrossRight != postion_touch_off  && CrossLeft != postion_touch_off )
                if(g_IO.CrossLeft != postion_touch_off )
				{			
					return 1;
				}
			}	
		}else{
			if(g_can_data.Hrun <= -50 && g_can_data.Hrun >= -120)
			{
				if(g_IO.CrossLeft != postion_touch_off)
				{			
					return 1;
				}	
			}
					//160
			if(g_can_data.Hrun <= -186 && g_can_data.Hrun >= -256)
			{
//				if(CrossRight != postion_touch_off  && CrossLeft != postion_touch_off )
                if(g_IO.CrossRight != postion_touch_off )
				{			
					return 1;
				}
			}
		}

	}
	return 0;
}
void Safty_Check(void)
{
	Rack_Falling_Check();
	Check_Stop_Zrun_Value();
    if(Check_Rever_Err() ==1)
    {
        Motor_RunZ_stop();		
        Err_Dingwei = 1;
        Err_HDingwei = 1;
        RamData.z_run_s_commd = 0;
        RamData.h_run_s_commd = 0;
        RamData.run_begin = order_stop;
		motor_run.run_begin = order_stop;
        Alarm_state = 1;
        WCS_Ack(1);	        
    }	
	
}

static unsigned char scan_check_coordinate(void)
{
	if((RamData.zhuanwanban == 1)||(RamData.zhuanwanban == 2) || (RamData.zhuanwanban == 6)) //转弯板、等待位上报
	{ 
		// if(0==StrCmp((u8*)&RamData.TP_end_id[0],&RamData.TP_sacn_point[1],3)) //扫码值与终点坐标相同   第一位为属性位，后3位为x,y,z坐标
		if((RamData.TP_end_id[0] == g_scan_data.x) && (RamData.TP_end_id[1] == g_scan_data.y) && (RamData.TP_end_id[2] == g_scan_data.z))
		{
			scan.flag=1;
		}else{				
            RamData.scan_twice_flag = 1;
            //坐标校验不对报警：1.车跑错  2.读取RFID信息有误
            if(++motor_run.location_scan_tim >10) //现场复位后扫码正常，扫码值与起点不同，重新读码，超过5s还没读出，报警
            {
                motor_run.location_scan_tim = 0;                               
                Err_scan  = 1;//坐标校验不对报警：1.车跑错  2.读取RFID信息有误
                RamData.z_run_s_commd = 0;
                RamData.h_run_s_commd = 0;
                // LS_ClearCount(ZrunID); // 清除行走编码器的值		
                motor_run.run_begin = order_stop;
                WCS_Ack(1);	
                
            }
            return 1;
            
		}
	}else if(RamData.zhuanwanban == 3) //提升机
	{
		// if(0==StrCmp((u8*)&RamData.TP_end_id[0],&RamData.TP_sacn_point[1],2)) //提升机校验X、Y
		if(g_scan_data.x == RamData.TP_end_id[0] && g_scan_data.y == RamData.TP_end_id[1])
		{
//			scan.flag=1;
		}else{
			if(++motor_run.location_scan_tim >10) //现场复位后扫码正常，扫码值与起点不同，重新读码，超过5s还没读出，报警
			{
				motor_run.location_scan_tim = 0;
				Err_scan  = 1;//坐标校验不对报警：1.车跑错  2.读取RFID信息有误
				RamData.z_run_s_commd = 0;
				RamData.h_run_s_commd = 0;
				// LS_ClearCount(ZrunID); // 清除行走编码器的值		
				motor_run.run_begin = order_stop;
				WCS_Ack(1);	
			}
            return 1;
		}								 	
	}
    return 0;
}



void Motor_RunZ_stop(void)
{
#if MOTOR_TYPE == 1
	LS_stop(2,ZrunID);
#elif MOTOR_TYPE == 4
	SH_stop(2,ZrunID);
#endif
}
void Motor_RunZ_Low(unsigned char dir)
{
	// 
    RssiCancelSample();
#if MOTOR_TYPE == 1	

		unsigned int Check_Z_LowV = Zrun_LowV;
		unsigned int Check_Z_HandV = Zrun_handV;
	
		if(Check_Z_LowV>5491) //0.015m/s
		{
			Check_Z_LowV = 4392; //0.012m/s
		}else{
			Check_Z_LowV = Zrun_LowV;
		}
		
		if(Check_Z_HandV>109900){
			Check_Z_HandV = 109816; //0.3m/s
		}else{
			Check_Z_HandV = Zrun_handV;
		}		
		
		if(RamData.web_location == 1)
		{
			LS_stop_Dece(250000,ZrunID);
		}else
		{
			LS_stop_Dece(90000,ZrunID);
		}
	
		if(dir == 1){//向前
#if CHANGE_FRONT_BACK_DIR  
            LS_jog(Check_Z_LowV,ZrunID);
#else
            LS_jog(-Check_Z_LowV,ZrunID);
#endif            
			
		}else if(dir == 2)//向后
		{
#if CHANGE_FRONT_BACK_DIR  
            LS_jog(-Check_Z_LowV,ZrunID);
#else
            LS_jog(Check_Z_LowV,ZrunID);
#endif              
		}else if(dir == 3)
		{
#if CHANGE_FRONT_BACK_DIR  
            LS_jog(Check_Z_HandV,ZrunID);
#else
            LS_jog(-Check_Z_HandV,ZrunID);
#endif              
            
		}else if(dir == 4)
		{
#if CHANGE_FRONT_BACK_DIR  
            LS_jog(-Check_Z_HandV,ZrunID);
#else
            LS_jog(Check_Z_HandV,ZrunID);
#endif              
            
		}

#elif MOTOR_TYPE == 4
		
		unsigned int Check_Z_LowV = Zrun_LowV;
		unsigned int Check_Z_HandV = Zrun_handV;
	
		if(Check_Z_LowV>5491) //0.015m/s
		{
			Check_Z_LowV = 4392; //0.012m/s
		}else{
			Check_Z_LowV = Zrun_LowV;
		}
		
		if(Check_Z_HandV>109900){
			Check_Z_HandV = 109816; //0.3m/s
		}else{
			Check_Z_HandV = Zrun_handV;
		}		
		
		if(RamData.web_location == 1)
		{
			motor_set_stop_dec(200000,ZrunID);
		}else
		{
			motor_set_stop_dec(80000,ZrunID);
		}
	
		if(dir == 1){//向前
			motor_jog(-Check_Z_LowV,ZrunID);
		}else if(dir == 2)//向后
		{
			motor_jog(Check_Z_LowV,ZrunID);
		}else if(dir == 3)
		{
			motor_jog(-Check_Z_HandV,ZrunID);
		}else if(dir == 4)
		{
			motor_jog(Check_Z_HandV,ZrunID);
		}	
#endif
}

void Motor_RunH_stop(void)
{
#if MOTOR_TYPE == 1 
	LS_stop(2,HrunID);
#elif MOTOR_TYPE == 4
	SH_stop(2,HrunID);
#endif
}


void Motor_RunH_Low(unsigned char dir)
{
    RssiCancelSample();
	unsigned int Check_H_LowV = Hrun_LowV;
	unsigned int Check_H_HandV = Hrun_handV;

#if MOTOR_TYPE == 1
	if(Check_H_LowV>4600){
		Check_H_LowV = 4508; //0.015m/s
	}else{
		Check_H_LowV = Hrun_LowV;
	}
	
	if(Check_H_HandV>91000){
		Check_H_HandV = 90169; //0.3m/s
	}else{
		Check_H_HandV = Hrun_handV;
	}		
	
	if(RamData.web_location == 1)
	{
		LS_stop_Dece(200000,ZrunID);
	}else
	{
		LS_stop_Dece(90000,ZrunID);
	}
	
	if(dir == 1){//向前
		LS_jog(Check_H_LowV,ZrunID); 
	}else if(dir == 2)//向后
	{
		LS_jog(-Check_H_LowV,ZrunID);
	}else if(dir == 3)
	{
		LS_jog(Check_H_HandV,ZrunID);
	}else if(dir == 4)
	{
		LS_jog(-Check_H_HandV,ZrunID);
	}else if(dir == 5)
	{
		LS_jog(0.05f*300563.41f,ZrunID);
	}else if(dir == 6)
	{
		LS_jog(-0.05f*300563.41f,ZrunID);
	}
#elif MOTOR_TYPE == 4
	
	
	if(Check_H_LowV>4600){
		Check_H_LowV = 4508; //0.015m/s
	}else{
		Check_H_LowV = Hrun_LowV;
	}
	
	if(Check_H_HandV>91000){
		Check_H_HandV = 90169; //0.3m/s
	}else{
		Check_H_HandV = Hrun_handV;
	}		
	
	if(g_web_data.web_location == 1)
	{
		motor_set_stop_dec(200000,ZrunID);
	}else
	{
		motor_set_stop_dec(80000,ZrunID);
	}
	
	if(dir == 1){//向前
		motor_jog(Check_H_LowV,ZrunID); 
	}else if(dir == 2)//向后
	{
		motor_jog(-Check_H_LowV,ZrunID);
	}else if(dir == 3)
	{
		motor_jog(Check_H_HandV,ZrunID);
	}else if(dir == 4)
	{
		motor_jog(-Check_H_HandV,ZrunID);
	}else if(dir == 5)
	{
		motor_jog(0.05f*300563.41f,ZrunID);
	}else if(dir == 6)
	{
		motor_jog(-0.05f*300563.41f,ZrunID);
	}
#endif
}

void motor_jacking_stop(void)
{
	motor_stop(2,JackID);	
	usleep(2000);
    CANsend.flag = 0;
	// g_web_data.telescope_init =2;
}


//-----------------------------------------------直行电机动作-----------------------------------------------------//
void motor_run_Z(void) 
{ 
	motor_run.first_into_location = 1;

	float DecDistance_KZ = FlashInfo.runZ_s0;
	
	if((DecDistance_KZ<1.0f) || (DecDistance_KZ>1.02f)) DecDistance_KZ = 1.012f; //提前减速位移系数
	
	//跑过保护，防撞
    //不纠偏
    // if(scan.encode_check_state != 1)
    // {   
        if((fabs(g_can_data.Zrun)) > (fabs(RamData.Zrun_s_commd_record) + 300 )) //驱动器上传距离大于命令距离，停止
        {		
            Motor_RunZ_stop();		
            // if((fabs(g_can_data.Zrun)) <= (fabs(RamData.Zrun_s_commd_record) + 150 )) //超过定位点的距离小于10cm，驱动器动作完成，还在能检测到定位片距离内，切到定位步骤
            // {	
            //     if(g_can_data.ReachPosition)	RamData.debugbuf[0] = 9;
            // }else{
                Err_Dingwei = 1;
                RamData.z_run_s_commd = 0;
                motor_run.run_begin = order_stop;
                WCS_Ack(1);	
            // }
            return;
        }
    // }else
    // {
	// 	if((fabs(g_can_data.Zrun)) > (fabs(RamData.z_run_s_commd) + 400 )) //驱动器上传距离大于命令距离+400，停止并报警
	// 	{		
	// 		Motor_RunZ_stop();
	// 		//Err_Dingwei = 1;
	// 		RamData.z_run_s_commd = 0;
	// 		motor_run.run_begin = order_stop;
	// 		Alarm_state = 1;
	// 		WCS_Ack(1);				
	// 		return ;
	// 	}            
    // }
	
	if((g_IO.Front_thing||g_IO.Back_thing) && (RamData.jack_dir == 3)) //有货且举起,减速行走
	{

		//防止横杆影响
        // if((g_can_data.ReachPosition)&&(fabs(g_can_data.Zrun)>300)&&(fabs(RamData.z_run_s_commd-g_can_data.Zrun)<800))
        // {
        //     avoid_obstacle.obstacle_state = 0;  //避障结束
        // }

    //     if(scan.encode_check_state == 1)
    //     {
    //         //到位检测
    //         if((g_can_data.ReachPosition)&&(fabs(g_can_data.Zrun)>300)&&(fabs(RamData.z_run_s_commd-g_can_data.Zrun)<500))
    //         {
    //             avoid_obstacle.obstacle_state = 0;  //避障结束
                
    //             if(fabs(g_can_data.Zrun)-fabs(RamData.z_run_s_commd)>-100) //定位片前100mm开始检测定位片
    //             { 
    //                 if(FlashInfo.close_hole_location != 1) // !=1 启用孔定位
    //                 {
    //                     if(RamData.zhuanwanban==0) //孔定位
    //                     { 
    //                         if ((g_IO.StraightPostion1 == postion_touch_on) || (g_IO.StraightPostion2 == postion_touch_on) ||
    //                             ((g_IO.StraightPostion1 == postion_touch_off)&&(g_IO.StraightPostion2 == postion_touch_off)&&((g_IO.Hole_math_X==postion_touch_off)||(g_IO.Hole_math_Y==postion_touch_off)))||
    //                             (fabs(g_can_data.Zrun) > (fabs(RamData.z_run_s_commd)-50)) )
    //                         {							
    //                             RamData.debugbuf[0] = 9;
    //                         }		
    //                     }else
    //                     {
    //                         if ((g_IO.StraightPostion1 == postion_touch_on) || (g_IO.StraightPostion2 == postion_touch_on) || (fabs(g_can_data.Zrun) > (fabs(RamData.z_run_s_commd)-50)))
    //                         {							
    //                             RamData.debugbuf[0] = 9;
    //                         }				
    //                     }
    //                 }else
    //                 {
    //                     if ((g_IO.StraightPostion1 == postion_touch_on) || (g_IO.StraightPostion2 == postion_touch_on) || (fabs(g_can_data.Zrun) > (fabs(RamData.z_run_s_commd)-50)))
    //                     {							
    //                         RamData.debugbuf[0] = 9;
    //                     }				
    //                 }
    //             }
    //             if(RamData.z_run_s_commd > 0)
    //             {
    // //				Motor_RunZ_Low(2);	
    //                 motor_run.run_zero_t = 2;
    //             }else{
    // //				Motor_RunZ_Low(1);	
    //                 motor_run.run_zero_t = 1;
    //             }	
    //             return;
    //         }
    //         //行走
    //         if(RamData.z_run_s_commd>0)
    //         {
    //             motor_ModeTwo(FlashInfo.run_a1,FlashInfo.run_a2,FlashInfo.run_Vmax,RamData.z_run_s_commd-10, ZrunID);//直行提前减速
    //         }else
    //         {
    //             motor_ModeTwo(FlashInfo.run_a1,FlashInfo.run_a2,FlashInfo.run_Vmax,RamData.z_run_s_commd+10, ZrunID);//直行提前减速
    //         }            
    //     }else //不纠偏
        {        
            //到位检测
            if((g_can_data.ReachPosition)&&(fabs(g_can_data.Zrun)>300)&&(fabs(RamData.z_run_s_commd-g_can_data.Zrun)<400))
            {
                // avoid_obstacle.obstacle_state = 0;  //避障结束
                
                if(fabs(g_can_data.Zrun-RamData.z_run_s_commd)<280) //定位片前280mm开始检测定位片，总距离387mm
                { 
                    // if(FlashInfo.close_hole_location != 1) // !=1 启用孔定位
                    {
                        if(RamData.zhuanwanban==0) //孔定位
                        { 
                            if ((g_IO.StraightPostion1 == postion_touch_on) || (g_IO.StraightPostion2 == postion_touch_on) ||\
                                ((g_IO.StraightPostion1 == postion_touch_off)&&(g_IO.StraightPostion2 == postion_touch_off)&&((g_IO.Hole_math_X==postion_touch_off)||(g_IO.Hole_math_Y==postion_touch_off)))||\
                                (fabs(g_can_data.Zrun) > (fabs(RamData.z_run_s_commd)-50)) )
                            {							
                                RamData.debugbuf[0] = 9;
                            }		
                        }else
                        {
                            if ((g_IO.StraightPostion1 == postion_touch_on) || (g_IO.StraightPostion2 == postion_touch_on) || (fabs(g_can_data.Zrun) > (fabs(RamData.z_run_s_commd)-50)))
                            {							
                                RamData.debugbuf[0] = 9;
                            }				
                        }
                    }
					// else
                    // {
                    //     if ((g_IO.StraightPostion1 == postion_touch_on) || (g_IO.StraightPostion2 == postion_touch_on) || (fabs(g_can_data.Zrun) > (fabs(RamData.z_run_s_commd)-50)))
                    //     {							
                    //         RamData.debugbuf[0] = 9;
                    //     }                
                    // }
                }
                if(RamData.z_run_s_commd > 0)
                {
    //				Motor_RunZ_Low(2);	
                    motor_run.run_zero_t = 2;
                }else{
    //				Motor_RunZ_Low(1);	
                    motor_run.run_zero_t = 1;
                }	
                return;
            }
            //行走
            if(RamData.z_run_s_commd>0)
            {
                // motor_ModeTwo(FlashInfo.run_a1,FlashInfo.run_a2,FlashInfo.run_Vmax,RamData.z_run_s_commd/DecDistance_KZ-10, ZrunID);//直行提前减速
				motor_ModeTwo(FlashInfo.run_a1,FlashInfo.run_a2,FlashInfo.run_Vmax,RamData.z_run_s_commd/DecDistance_KZ-10, ZrunID);//直行提前减速
            }else
            {
                // motor_ModeTwo(FlashInfo.run_a1,FlashInfo.run_a2,FlashInfo.run_Vmax,RamData.z_run_s_commd/DecDistance_KZ+10, ZrunID);//直行提前减速
				motor_ModeTwo(FlashInfo.run_a1,FlashInfo.run_a2,FlashInfo.run_Vmax,RamData.z_run_s_commd/DecDistance_KZ+10, ZrunID);
            }
        }
		
	}else if(RamData.jack_dir == 2) //无货直行
	{ 
		if((g_can_data.ReachPosition)&&(fabs(g_can_data.Zrun)>300)&&(fabs(RamData.z_run_s_commd-g_can_data.Zrun)<400))
		{			
			// avoid_obstacle.obstacle_state = 0;  //避障结束
								
			if ( fabs(g_can_data.Zrun) > (fabs(RamData.z_run_s_commd) - 100)) //定位片前100开始检测定位
			{ 
                if(FlashInfo.close_hole_location != 1) // !=1 启用孔定位
                {
                    if(RamData.zhuanwanban==0) //孔定位
                    { 
                        if ((g_IO.StraightPostion1 == postion_touch_on) || (g_IO.StraightPostion2 == postion_touch_on) ||\
                            ((g_IO.StraightPostion1 == postion_touch_off)&&(g_IO.StraightPostion2 == postion_touch_off)&&((g_IO.Hole_math_X==postion_touch_off)||(g_IO.Hole_math_Y==postion_touch_off)))||\
                            (fabs(g_can_data.Zrun) > (fabs(RamData.z_run_s_commd)-50)) )
                        {							
                            RamData.debugbuf[0] = 9;
                        }		
                    }else
                    {
                        if ((g_IO.StraightPostion1 == postion_touch_on) || (g_IO.StraightPostion2 == postion_touch_on) || (fabs(g_can_data.Zrun) > (fabs(RamData.z_run_s_commd)-50)))
                        {							
                            RamData.debugbuf[0] = 9;
                        }				
                    }
                }else
                {                
                    if ((g_IO.StraightPostion1 == postion_touch_on) || (g_IO.StraightPostion2 == postion_touch_on) || (fabs(g_can_data.Zrun) > (fabs(RamData.z_run_s_commd)-50)))
                    {							
                        RamData.debugbuf[0] = 9;
                    }                                              
                }
			}
			if(RamData.z_run_s_commd > 0)
			{				
//				Motor_RunZ_Low(2);				
				motor_run.run_zero_t = 2;
			}else{
//				Motor_RunZ_Low(1);					
				motor_run.run_zero_t = 1;
			}	
			return;	
		}
		if(RamData.z_run_s_commd>0)
		{
			// motor_ModeTwo(FlashInfo.run_a1,FlashInfo.run_a2,FlashInfo.run_Vmax,RamData.z_run_s_commd-10, ZrunID);
			motor_ModeTwo(FlashInfo.run_a1,FlashInfo.run_a2,FlashInfo.run_Vmax,RamData.z_run_s_commd-10, ZrunID);

		}else
		{
			motor_ModeTwo(FlashInfo.run_a1,FlashInfo.run_a2,FlashInfo.run_Vmax,RamData.z_run_s_commd+10, ZrunID);
		}        
	}
}

void Motor_RunZ_location(unsigned char mode)
{
    // float DecDistance_KZ_Loc = FlashInfo.runZ_s0;
	float DecDistance_KZ_Loc = 1.012f;
	
	if((DecDistance_KZ_Loc<1.0f) || (DecDistance_KZ_Loc>1.015f)) DecDistance_KZ_Loc = 1.012f; //提前减速位移系数
 
	if(mode == 1)
	{
		CANsend.flag = 0;
		motor_run.run_begin = order_run_front;
	}
	else
	{
		if(fabs(g_can_data.Zrun)<(fabs(RamData.z_run_s_commd)+300) && fabs(g_can_data.Zrun)>(fabs(RamData.z_run_s_commd)-800)) //提升机里有300左右距离
		{
//            if(FlashInfo.close_hole_location != 1) // !=1 启用孔定位
            if(1)  //默认启用孔定位，有项目关闭孔定位再调整
            {
                if(RamData.zhuanwanban != 0) //定位片
                {
                    if((g_IO.StraightPostion1 == postion_touch_on) && (g_IO.StraightPostion2 == postion_touch_on))
                    {						
                        Motor_RunZ_stop();
                        motor_run.first_into_location = 0;
                        motor_run.run_zero_t = 0;
                        CANsend.flag = 0;
                        motor_run.RunGoZeroTm = 0;
                        if(++motor_run.run_endTm >= 10)
                        {
                            motor_run.run_endTm = 0;
                            if(fabs(g_can_data.Zrun - RamData.z_run_s_commd) >= 400) //判断编码器误差
                            {
                                Err_Scoder = 1; //误差较大
                                Alarm_state = 1;
                                RamData.z_run_s_commd = 0;
                                motor_run.run_begin = order_stop;
                                WCS_Ack(1);
                                // LS_ClearCount(ZrunID);
                                return;
                            }
                            if(FlashInfo.TCP_UDP_type == 2 || RamData.task_source == SHUTTLE_TASK_SOURCE_SELF) //连PES或本地任务均进行到点扫码校验
                            {
                                if(scan_check_coordinate() == 1) return;
                            }
    //                        encoder_adjust_runK();
                            
                            motor_run.RunGoZeroTm = 0;
                             FlashInfo.Mileage += (RamData.z_run_s_commd / 1000.0f);
                             Write_Data_To_Json(CONFIG_FILE_PATH, "Mileage", FlashInfo.Mileage);
                            // upFlashinfo_data((unsigned char*)&FlashInfo.Mileage-(unsigned char*)&FlashInfo.MakeTime,(unsigned char*)&FlashInfo.Mileage,sizeof(FlashInfo.Mileage));
                            RamData.z_run_s_commd = 0;								
                            motor_run.run_begin = order_stop;
                            
                            pthread_mutex_lock(&RamData_mutex);
                            CopyRam(RamData.TP_end_id,RamData.TP_target_point,3);
                            RamData.taskResult = 0;	//任务执行成功
                            RamData.trajectory_active = 0;
                            if (RamData.run_mode == 1 && !RamData.encode_adjust_flag && !RamData.encode_adjust_flagH)
                                RssiRequestSample(RamData.TP_target_point[0], RamData.TP_target_point[1], RamData.TP_target_point[2]);
                            pthread_mutex_unlock(&RamData_mutex);
                            WCS_Ack(0);		
                            if(RamData.encode_adjust_flag || RamData.encode_adjust_flagH)
                            {
                                RamData.encode_adjust_flag = 0;
                                RamData.encode_adjust_flagH = 0;
                                return;
                            }
							motor_clear_count(ZrunID);
							LOG_INFO("完成任务：任务号=%d",RamData.taskNo);						   
							  
                        }
                    }else if((g_IO.StraightPostion1 == postion_touch_on) && (g_IO.StraightPostion2 == postion_touch_off))
                    {
                        if(motor_run.run_zero_t!=2)
                        {
                            motor_run.first_into_location = 0;
                            if(++motor_run.run_zero_times<3)
                            {
                                Motor_RunZ_stop();
                                CANsend.flag = 0;
                                return;
                            }
                        }
                        motor_run.run_zero_times = 0;
                        motor_run.run_zero_t = 2;
                        CANsend.flag = 0;
                        motor_run.run_endTm = 0;
                        if(motor_run.first_into_location != 1) Motor_RunZ_Low(2);	
                    }else if((g_IO.StraightPostion1 == postion_touch_off) && (g_IO.StraightPostion2 == postion_touch_on))
                    {
                        if(motor_run.run_zero_t!=1)
                        {
                            motor_run.first_into_location = 0;
                            if(++motor_run.run_zero_times<3)
                            {
                                Motor_RunZ_stop();
                                CANsend.flag = 0;
                                return;
                            }
                        }
                        motor_run.run_zero_times = 0;
                        motor_run.run_zero_t = 1;
                        CANsend.flag = 0;
                        motor_run.run_endTm = 0;
                        if(motor_run.first_into_location != 1) Motor_RunZ_Low(1);	
                    }else if((g_IO.StraightPostion1 == postion_touch_off) && (g_IO.StraightPostion2 == postion_touch_off))
                    {						
                        if(fabs(g_can_data.Zrun)>(fabs(RamData.z_run_s_commd)+100)) //两个光电都没触发，编码器值大于上位值+100，反向找点，避免撞货
                        {
                            if(RamData.z_run_s_commd > 0) //反向走
                            {
                                if(motor_run.run_zero_t != 1)
                                {
                                    if(++motor_run.run_zero_times<3)
                                    {
                                        Motor_RunZ_stop();
                                        CANsend.flag = 0;
                                        return;										
                                    }
                                }
                                motor_run.run_zero_times = 0;								
                                Motor_RunZ_Low(1);	
                                motor_run.run_zero_t = 1;
                            }else{
                                if(motor_run.run_zero_t != 2)
                                {
                                    if(++motor_run.run_zero_times<3)
                                    {
                                        Motor_RunZ_stop();
                                        CANsend.flag = 0;
                                        return;										
                                    }
                                }
                                motor_run.run_zero_times = 0;											
                                Motor_RunZ_Low(2);	
                                motor_run.run_zero_t = 2;
                            }
                            RamData.loc_reverse_flag = 1;
                        }else if(fabs(g_can_data.Zrun)<=fabs(RamData.z_run_s_commd)) //两个光电都没触发，编码器值小于上位距离值，正常向前找点
                        {						
    //							if(motor_run.run_zero_t == 1) 
    //							{
    //								Motor_RunZ_Low(1);
    //								
    //							}else if(motor_run.run_zero_t == 2)
    //							{
    //								Motor_RunZ_Low(2);	
    //							}
                        }

                        
                    }				
                }else{  //孔定位、充电桩                
                    if(((g_IO.StraightPostion1 == postion_touch_on) && (g_IO.StraightPostion2 == postion_touch_on))||
                        ((g_IO.StraightPostion1 == postion_touch_off) && (g_IO.StraightPostion2 == postion_touch_off)&&(g_IO.Hole_math_X == 0) && (g_IO.Hole_math_Y == 0)))
                    {
						#ifdef DEGUG_PRINTF   
							LOG_DEBUG("motor.c-Motor_RunZ_location finished\n");
							LOG_DEBUG("g_IO.StraightPostion1=%d g_IO.StraightPostion2=%d g_IO.Hole_math_X=%d g_IO.Hole_math_Y=%d\n",g_IO.StraightPostion1,g_IO.StraightPostion2,g_IO.Hole_math_X,g_IO.Hole_math_Y);
						#endif
                        Motor_RunZ_stop();
                        CANsend.flag = 0;
                        motor_run.first_into_location = 0;
                        motor_run.run_zero_t = 0;
                        motor_run.RunGoZeroTm = 0;
                        if(++motor_run.run_endTm >= 10)
                        {
                            motor_run.run_endTm = 0;
                            if(fabs(g_can_data.Zrun - RamData.z_run_s_commd) >= FlashInfo.DvalueS) //判断编码器误差
                            {
								#ifdef DEGUG_PRINTF   
									LOG_DEBUG("motor.c-Motor_RunZ_location DvalueS error\n");
								#endif	
                                Err_Scoder = 1; //误差较大
								RamData.err_total = 1;
                                Alarm_state = 1;
                                RamData.z_run_s_commd = 0;
                                motor_run.run_begin = order_stop;
                                WCS_Ack(1);
                                // LS_ClearCount(ZrunID);
                                return;
                            }                       
                            if(FlashInfo.TCP_UDP_type == 2 || RamData.task_source == SHUTTLE_TASK_SOURCE_SELF) //连PES或本地任务均进行到点扫码校验
                            {
                                if(scan_check_coordinate() == 1) return;
                            }
                            // encoder_adjust_runK();
                            motor_run.RunGoZeroTm = 0;
                             FlashInfo.Mileage += (fabs(RamData.z_run_s_commd) / 1000.0f);
                             Write_Data_To_Json(CONFIG_FILE_PATH, "Mileage", FlashInfo.Mileage);
                            // upFlashinfo_data((unsigned char*)&FlashInfo.Mileage-(unsigned char*)&FlashInfo.MakeTime,(unsigned char*)&FlashInfo.Mileage,sizeof(FlashInfo.Mileage));
                            RamData.z_run_s_commd = 0;								
                            motor_run.run_begin = order_stop;
                            // battery.rx_success = 2;
                            pthread_mutex_lock(&RamData_mutex);
                            CopyRam(RamData.TP_end_id,RamData.TP_target_point,3);
                            RamData.taskResult = 0;	//任务执行成功
                            RamData.trajectory_active = 0;
                            if (RamData.run_mode == 1 && !RamData.encode_adjust_flag && !RamData.encode_adjust_flagH)
                                RssiRequestSample(RamData.TP_target_point[0], RamData.TP_target_point[1], RamData.TP_target_point[2]);
                            pthread_mutex_unlock(&RamData_mutex);
                            WCS_Ack(0);	
                            if(RamData.encode_adjust_flag || RamData.encode_adjust_flagH)
                            {
                                RamData.encode_adjust_flag = 0;
                                RamData.encode_adjust_flagH = 0;
                                return;
                            }
                            motor_clear_count(ZrunID); 
							LOG_INFO("完成任务：任务号=%d",RamData.taskNo);			
                            // uart_init(84,9600);                         
                        }
                    }else if((g_IO.StraightPostion1 == postion_touch_on) && (g_IO.StraightPostion2 == postion_touch_off))
                    {
						#ifdef DEGUG_PRINTF   
							LOG_DEBUG("motor.c-Motor_RunZ_location: g_IO.StraightPostion1 == postion_touch_on\n");
						#endif
                        if(motor_run.run_zero_t!=2)
                        {
                            motor_run.first_into_location = 0;
                            if(++motor_run.run_zero_times<3)
                            {
                                Motor_RunZ_stop();
                                CANsend.flag = 0;
                                return;
                            }
                        }
                        motor_run.run_zero_times = 0;
                        motor_run.run_zero_t = 2;
                        CANsend.flag = 0;
                        motor_run.run_endTm = 0;
                        if(motor_run.first_into_location != 1) Motor_RunZ_Low(2);	
                    }else if((g_IO.StraightPostion1 == postion_touch_off) && (g_IO.StraightPostion2 == postion_touch_on))
                    {
						#ifdef DEGUG_PRINTF   
							LOG_DEBUG("motor.c-Motor_RunZ_location: g_IO.StraightPostion2 == postion_touch_on\n");
						#endif						
                        if(motor_run.run_zero_t!=1)
                        {
                            motor_run.first_into_location = 0;
                            if(++motor_run.run_zero_times<3)
                            {
                                Motor_RunZ_stop();
                                CANsend.flag = 0;
                                return;
                            }
                        }
                        motor_run.run_zero_times = 0;
                        motor_run.run_zero_t = 1;
                        CANsend.flag = 0;
                        motor_run.run_endTm = 0;
                        if(motor_run.first_into_location != 1) Motor_RunZ_Low(1);		
                    }else if((g_IO.Hole_math_X == 0) && (g_IO.Hole_math_Y == 1))
                    {
						#ifdef DEGUG_PRINTF   
							LOG_DEBUG("motor.c-Motor_RunZ_location: g_IO.Hole_math_X == 0\n");
						#endif						
                        if(motor_run.run_zero_t!=2)
                        {
                            motor_run.first_into_location = 0;
                            if(++motor_run.run_zero_times<3)
                            {
                                Motor_RunZ_stop();
                                CANsend.flag = 0;
                                return;
                            }
                        }
                        motor_run.run_zero_times = 0;
                        motor_run.run_zero_t = 2;
                        CANsend.flag = 0;
                        motor_run.run_endTm = 0;
                        if(motor_run.first_into_location != 1) Motor_RunZ_Low(2);
                    }else if((g_IO.Hole_math_X == 1) && (g_IO.Hole_math_Y == 0))
                    {
						#ifdef DEGUG_PRINTF   
							LOG_DEBUG("motor.c-Motor_RunZ_location: g_IO.Hole_math_X == 1\n");
						#endif						
                        if(motor_run.run_zero_t!=1)
                        {
                            motor_run.first_into_location = 0;
                            if(++motor_run.run_zero_times<3)
                            {
                                Motor_RunZ_stop();
                                CANsend.flag = 0;
                                return;
                            }
                        }
                        motor_run.run_zero_times = 0;
                        motor_run.run_zero_t = 1;
                        CANsend.flag = 0;
                        motor_run.run_endTm = 0;
                        if(motor_run.first_into_location != 1) Motor_RunZ_Low(1);
                    }				
                    else if((g_IO.Hole_math_X == 1) && (g_IO.Hole_math_Y == 1))
                    {											
                        if(fabs(g_can_data.Zrun)>(fabs(RamData.z_run_s_commd)+80)) //两个光电都没触发，编码器值大于上位值+50，反向找点，避免撞货
                        {
                            if(RamData.z_run_s_commd > 0) //反向走
                            {
                                if(motor_run.run_zero_t != 1)
                                {								
                                    if(++motor_run.run_zero_times<3)
                                    {
                                        Motor_RunZ_stop();
                                        CANsend.flag = 0;
                                        return;										
                                    }
                                }
                                motor_run.run_zero_times = 0;								
                                Motor_RunZ_Low(1);	
                                motor_run.run_zero_t = 1;
                            }else{
                                if(motor_run.run_zero_t != 2)
                                {								
                                    if(++motor_run.run_zero_times<3)
                                    {
                                        Motor_RunZ_stop();
                                        CANsend.flag = 0;
                                        return;										
                                    }
                                }
                                motor_run.run_zero_times = 0;											
                                Motor_RunZ_Low(2);	
                                motor_run.run_zero_t = 2;
                            }							
                        }else if(fabs(g_can_data.Zrun)<=fabs(RamData.z_run_s_commd)) //两个光电都没触发，编码器值小于上位距离值，正常向前找点
                        {						
    //							if(motor_run.run_zero_t == 1) 
    //							{
    //								Motor_RunZ_Low(1);
    //								
    //							}else if(motor_run.run_zero_t == 2)
    //							{
    //								Motor_RunZ_Low(2);	
    //							}
                        }						
                        
                    }else if((g_IO.StraightPostion1 == postion_touch_off) && (g_IO.StraightPostion2 == postion_touch_off))
                    {						
                        if(fabs(g_can_data.Zrun)>(fabs(RamData.z_run_s_commd)+80)) //两个光电都没触发，编码器值大于上位值+50，反向找点，避免撞货
                        {
                            if(RamData.z_run_s_commd > 0) //反向走
                            {
                                if(motor_run.run_zero_t != 1)
                                {								
                                    if(++motor_run.run_zero_times<3)
                                    {
                                        Motor_RunZ_stop();
                                        CANsend.flag = 0;
                                        return;										
                                    }
                                }
                                motor_run.run_zero_times = 0;								
                                Motor_RunZ_Low(1);	
                                motor_run.run_zero_t = 1;
                            }else{
                                if(motor_run.run_zero_t != 2)
                                {								
                                    if(++motor_run.run_zero_times<3)
                                    {
                                        Motor_RunZ_stop();
                                        CANsend.flag = 0;
                                        return;										
                                    }
                                }
                                motor_run.run_zero_times = 0;											
                                Motor_RunZ_Low(2);	
                                motor_run.run_zero_t = 2;
                            }
                            RamData.loc_reverse_flag = 1;
                        }else if(fabs(g_can_data.Zrun)<=fabs(RamData.z_run_s_commd)) //两个光电都没触发，编码器值小于上位距离值，正常向前找点
                        {						
    //							if(motor_run.run_zero_t == 1) 
    //							{
    //								Motor_RunZ_Low(1);
    //								
    //							}else if(motor_run.run_zero_t == 2)
    //							{
    //								Motor_RunZ_Low(2);	
    //							}
                        }
                    }				
                }            
            }
//            else //关闭孔定位
//            {
//                    if((g_IO.StraightPostion1 == postion_touch_on) && (g_IO.StraightPostion2 == postion_touch_on))
//                    {
//                        Motor_RunZ_stop();
//                        motor_run.first_into_location = 0;
//                        motor_run.run_zero_t = 0;
//                        CANsend.flag = 0;
//                        motor_run.RunGoZeroTm = 0;
//                        if(++motor_run.run_endTm >= 10)
//                        {
//                            motor_run.run_endTm = 0;
//                            if(fabs(g_can_data.Zrun - RamData.z_run_s_commd) >= FlashInfo.DvalueS) //判断编码器误差
//                            {
//                                //Err_Scoder = 1; //误差较大
//                                Alarm_state = 1;
//                                RamData.z_run_s_commd = 0;
//                                motor_run.run_begin = order_stop;
//                                WCS_Ack(1);
//                                // LS_ClearCount(ZrunID);
//                                return;
//                            }

//                            if(scan_check_coordinate() == 1) return;
//    //                        encoder_adjust_runK();
//                            
//                            motor_run.RunGoZeroTm = 0;
//                            FlashInfo.Mileage += (RamData.z_run_s_commd / 1000.0f);
//                            upFlashinfo_data((unsigned char*)&FlashInfo.Mileage-(unsigned char*)&FlashInfo.MakeTime,(unsigned char*)&FlashInfo.Mileage,sizeof(FlashInfo.Mileage));
//                            RamData.z_run_s_commd = 0;								
//                            motor_run.run_begin = order_stop;
//                            
//                            CopyRam(RamData.TP_end_id,RamData.TP_target_point,3);
//                            RamData.taskResult =0;	//任务执行成功
//                            WCS_Ack(0);		
//                            if(RamData.encode_adjust_flag || RamData.encode_adjust_flagH)
//                            {
//                                RamData.encode_adjust_flag = 0;
//                                RamData.encode_adjust_flagH = 0;
//                                return;
//                            }
//                            motor_clear_count(ZrunID); 
//                            uart_init(84,9600);                        
//                        }
//                    }else if((g_IO.StraightPostion1 == postion_touch_on) && (g_IO.StraightPostion2 == postion_touch_off))
//                    {
//                        if(motor_run.run_zero_t!=2)
//                        {
//                            motor_run.first_into_location = 0;
//                            if(++motor_run.run_zero_times<3)
//                            {
//                                Motor_RunZ_stop();
//                                CANsend.flag = 0;
//                                return;
//                            }
//                        }
//                        motor_run.run_zero_times = 0;
//                        motor_run.run_zero_t = 2;
//                        CANsend.flag = 0;
//                        motor_run.run_endTm = 0;
//                        if(motor_run.first_into_location != 1) Motor_RunZ_Low(2);	
//                    }else if((g_IO.StraightPostion1 == postion_touch_off) && (g_IO.StraightPostion2 == postion_touch_on))
//                    {
//                        if(motor_run.run_zero_t!=1)
//                        {
//                            motor_run.first_into_location = 0;
//                            if(++motor_run.run_zero_times<3)
//                            {
//                                Motor_RunZ_stop();
//                                CANsend.flag = 0;
//                                return;
//                            }
//                        }
//                        motor_run.run_zero_times = 0;
//                        motor_run.run_zero_t = 1;
//                        CANsend.flag = 0;
//                        motor_run.run_endTm = 0;
//                        if(motor_run.first_into_location != 1) Motor_RunZ_Low(1);	
//                    }else if((g_IO.StraightPostion1 == postion_touch_off) && (g_IO.StraightPostion2 == postion_touch_off))
//                    {						
//                        if(fabs(g_can_data.Zrun)>(fabs(RamData.z_run_s_commd)+100)) //两个光电都没触发，编码器值大于上位值+100，反向找点，避免撞货
//                        {
//                            if(RamData.z_run_s_commd > 0) //反向走
//                            {
//                                if(motor_run.run_zero_t != 1)
//                                {
//                                    if(++motor_run.run_zero_times<3)
//                                    {
//                                        Motor_RunZ_stop();
//                                        CANsend.flag = 0;
//                                        return;										
//                                    }
//                                }
//                                motor_run.run_zero_times = 0;								
//                                Motor_RunZ_Low(1);	
//                                motor_run.run_zero_t = 1;
//                            }else{
//                                if(motor_run.run_zero_t != 2)
//                                {
//                                    if(++motor_run.run_zero_times<3)
//                                    {
//                                        Motor_RunZ_stop();
//                                        CANsend.flag = 0;
//                                        return;										
//                                    }
//                                }
//                                motor_run.run_zero_times = 0;											
//                                Motor_RunZ_Low(2);	
//                                motor_run.run_zero_t = 2;
//                            }
//                            RamData.loc_reverse_flag = 1;
//                        }else if(fabs(g_can_data.Zrun)<=fabs(RamData.z_run_s_commd)) //两个光电都没触发，编码器值小于上位距离值，正常向前找点
//                        {						
//    //							if(motor_run.run_zero_t == 1) 
//    //							{
//    //								Motor_RunZ_Low(1);
//    //								
//    //							}else if(motor_run.run_zero_t == 2)
//    //							{
//    //								Motor_RunZ_Low(2);	
//    //							}
//                        }

//                        
//                    }                
//            }
            
            if(RamData.loc_reverse_flag == 1) //反向过，增加30s回头定位时间
            {
                float min_distance = 0;
                if(RamData.hasrack==1) 
                {
                    min_distance = fabs(RamData.z_run_s_commd)/DecDistance_KZ_Loc-100;
                }else
                {
                    min_distance = fabs(RamData.z_run_s_commd)-100;
                }
                if((++motor_run.RunGoZeroTm >= 1200) || (fabs(g_can_data.Zrun) < fabs(min_distance)) ) //40s 或 回头至位置模式前100
                {
                    motor_run.RunGoZeroTm = 0;
                    motor_run.run_endTm = 0;
                    Motor_RunZ_stop();
                    CANsend.flag = 0;
                    Err_Dingweiovertm = 1;  //定位超时
                    Err_Dingwei = 1;        //定位完成未检测到定位点
					RamData.err_total = 1;
                    Alarm_state = 1;
                    motor_run.run_begin = order_stop;
                    WCS_Ack(1);
                }
            }else
            {
                if(++motor_run.RunGoZeroTm >= 400) //20s
                {
                    motor_run.RunGoZeroTm = 0;
                    motor_run.run_endTm = 0;
                    Motor_RunZ_stop();
                    CANsend.flag = 0;
					RamData.err_total = 1;
                    Err_Dingweiovertm = 1; //定位超时
                    Err_Dingwei = 1; //定位完成未检测到定位点
                    Alarm_state = 1;
                    motor_run.run_begin = order_stop;
                    WCS_Ack(1);
                }                
            }
		}
		else //if(g_can_data.Zrun > (RamData.z_run_s_commd + Zrun_StopL - Zrun_StartL)) //超过目标位移100未找到光电
		{
            motor_run.RunGoZeroTm = 0;
			motor_run.run_endTm = 0;
			Motor_RunZ_stop();
			CANsend.flag = 0;
			Err_Dingweiovertm = 1; //定位超时
            LOG_ERROR("定位时编码器值不在终点范围内");
			RamData.err_total = 1;
			Alarm_state = 1;
			motor_run.run_begin = order_stop;
			WCS_Ack(1);
		}
	}
}

void motor_run_H(void)
{	
	float DecDistance_KH = FlashInfo.runH_s0;	
	motor_run.first_into_location = 1;

	if((DecDistance_KH<1.0f) || ((DecDistance_KH>1.015f))) DecDistance_KH = 1.012f;	
	
	if(scan.encode_check_state != 1) //未进行扫码校正，行走距离超过命令距离300mm
	{
		if((fabs(g_can_data.Hrun)) > (fabs(RamData.h_run_s_commd) + 300 )) //驱动器上传距离大于命令距离，停止
		{		
			Motor_RunH_stop();
			if((fabs(g_can_data.Hrun)) < (fabs(RamData.h_run_s_commd) + 100 )) //超过定位点的距离小于10cm，驱动器动作完成，还在能检测到定位片距离内，切到定位步骤
			{	
				if((g_can_data.ReachPosition))	
				{	
					RamData.debugbuf[0] = 9;
				}
			}else{
				Err_HDingwei = 1;
				RamData.h_run_s_commd = 0;
				motor_run.run_begin = order_stop;
				Alarm_state = 1;
				WCS_Ack(1);	
			}
			return ;
		}
	}else	//扫码校正
	{
		if((fabs(g_can_data.Hrun)) > (fabs(RamData.Hrun_s_commd_record) + 200 )) //驱动器上传距离大于命令距离+200，停止并报警
		{		
			Motor_RunH_stop();
			Err_HDingwei = 1;
			RamData.h_run_s_commd = 0;
			motor_run.run_begin = order_stop;
			Alarm_state = 1;
			WCS_Ack(1);				
			return ;
		}		
	}
	
//	if(g_IO.Front_thing || g_IO.Back_thing) //有货
    if((FlashInfo.flex_s_omore == 0 && RamData.hasrack==1) ||\
       (FlashInfo.flex_s_omore == 1 && (g_IO.Front_thing || g_IO.Back_thing))
      )
	{
		if(scan.encode_check_state == 1) //纠偏
		{
			if(((g_can_data.ReachPosition)&&(fabs(g_can_data.Hrun)>300)&&(fabs(RamData.h_run_s_commd-g_can_data.Hrun)<500)) ) //行走完成 
			{
				avoid_obstacle.obstacle_state = 0;
				if(fabs(g_can_data.Hrun)-fabs(RamData.h_run_s_commd)>(-10)) //距离行走完成50mm开始检测
				{
					if ((g_IO.CrossLeft == postion_touch_on) || (g_IO.CrossLeft == postion_touch_on) || (fabs(g_can_data.Hrun) > (fabs(RamData.h_run_s_commd)-50))) 
					{
						RamData.debugbuf[0] = 9;						
					}	
				}
				if(RamData.h_run_s_commd > 0)
				{					
//					Motor_RunH_Low(1);				
					motor_run.run_zero_t = 1; 
				}else
				{				
//					Motor_RunH_Low(2);					
					motor_run.run_zero_t = 2; 
				}	
                return;
			}
			if(RamData.h_run_s_commd>0)
			{
				motor_ModeTwo(FlashInfo.runH_a1,FlashInfo.runH_a2,FlashInfo.runH_Vmax,RamData.h_run_s_commd-10,HrunID);
			}else{
				motor_ModeTwo(FlashInfo.runH_a1,FlashInfo.runH_a2,FlashInfo.runH_Vmax,RamData.h_run_s_commd+10,HrunID);
			}            
		}else	//不纠偏
		{
			if((g_can_data.ReachPosition)&&(fabs(g_can_data.Hrun)>300)&&(fabs(RamData.h_run_s_commd-g_can_data.Hrun)<400)) //行走完成
			{				
				// avoid_obstacle.obstacle_state = 0; 
				if(fabs(g_can_data.Hrun-RamData.h_run_s_commd)<250) //定位片前30cm开始检测定位片
				{ 
					if ((g_IO.CrossLeft == postion_touch_on) || (g_IO.CrossRight == postion_touch_on) || (fabs(g_can_data.Hrun) > (fabs(RamData.h_run_s_commd)-50))) 
					{
						RamData.debugbuf[0] = 9;
					}
				}
				if(RamData.h_run_s_commd > 0)
				{
					// Motor_RunH_Low(1);	
					motor_run.run_zero_t = 1; 
				}else
				{
					// Motor_RunH_Low(2);	
					motor_run.run_zero_t = 2; 
				}				
			}else
            {
                motor_ModeTwo(FlashInfo.runH_a1,FlashInfo.runH_a2,FlashInfo.runH_Vmax,RamData.h_run_s_commd/DecDistance_KH,HrunID);
            
            }
		}		
	}else{ //无货

		if(RamData.h_run_s_commd>0)
		{
			motor_ModeTwo(FlashInfo.runH_a1,FlashInfo.runH_a2,FlashInfo.runH_Vmax,RamData.h_run_s_commd-10,HrunID);
		}else{
			motor_ModeTwo(FlashInfo.runH_a1,FlashInfo.runH_a2,FlashInfo.runH_Vmax,RamData.h_run_s_commd+10,HrunID);
		}

		if((g_can_data.ReachPosition)&&(fabs(g_can_data.Hrun)>300)&&(fabs(RamData.h_run_s_commd-g_can_data.Hrun)<400)) //行走完成 
		{
			#ifdef DEGUG_PRINTF   
			LOG_DEBUG("motor.c-Motor_RunH check run finish\n");
			#endif			
			// avoid_obstacle.obstacle_state = 0;
			if(fabs(g_can_data.Hrun)-fabs(RamData.h_run_s_commd)>(-50)) //距离行走完成50mm开始检测
			{
				if ((g_IO.CrossLeft == postion_touch_on) || (g_IO.CrossRight == postion_touch_on) || (fabs(g_can_data.Hrun) > (fabs(RamData.h_run_s_commd)-50))) 
				{
					RamData.debugbuf[0] = 9;						
				}	
			}
			if(RamData.h_run_s_commd > 0)
			{
				// Motor_RunH_Low(1);	
				motor_run.run_zero_t = 1; 
			}else
			{
				// Motor_RunH_Low(2);	
				motor_run.run_zero_t = 2; 
			}				
		}
	}

}


void Motor_RunH_location(unsigned char mode)
{
	if(mode == 1)
	{
		CANsend.flag = 0;
//		if(Before_Run_location() == 0) 
            motor_run.run_begin = order_run_Cross;
	}
	else
	{
		// if((g_can_data.Zrun > (RamData.h_run_s_commd - Zrun_StartL)) && (g_can_data.Zrun <= (RamData.h_run_s_commd + Zrun_StopL - Zrun_StartL))) //目标位移-80至80之间找定位光
		if((fabs(g_can_data.Hrun))<(fabs(RamData.h_run_s_commd)+300) || (fabs(g_can_data.Hrun))>(fabs(RamData.h_run_s_commd)-800))
		{
			if((g_IO.CrossLeft == postion_touch_on) && (g_IO.CrossRight == postion_touch_on))
			{					
				
				Motor_RunH_stop();
				motor_run.first_into_location = 0;
				motor_run.run_zero_t = 0;
				CANsend.flag = 0;
				motor_run.RunGoZeroTm = 0;
				scan.encode_check_state = 0;
				if(++motor_run.run_endTm >= 10) //500ms
				{
					motor_run.run_endTm = 0;						
					if((fabs(g_can_data.Hrun - RamData.h_run_s_commd)) > FlashInfo.DvalueC) //判断编码器误差
					{
						Err_Ccoder = 1; //误差较大
						#ifdef DEGUG_PRINTF   
						LOG_DEBUG("motor.c-Motor_RunH_location error encode\n");
						#endif
						Alarm_state = 1;
						RamData.h_run_s_commd=0;
						motor_run.run_begin = order_stop;
						// LS_ClearCount(HrunID); //清除行走编码器的值
						WCS_Ack(1);
						return;
					}	
					#ifdef DEGUG_PRINTF   
					LOG_DEBUG("motor.c-Motor_RunH_location finished\n");
					#endif
                    if(FlashInfo.TCP_UDP_type == 2 || RamData.task_source == SHUTTLE_TASK_SOURCE_SELF) //连PES或本地任务均进行到点扫码校验
                    {
					    if(scan_check_coordinate() == 1) return;
                    }	
                    // encoder_adjust_runK();
					motor_run.RunGoZeroTm = 0;
          //更新横行里程，写入config.json文件
					FlashInfo.HMileage += (fabs(RamData.h_run_s_commd) / 1000.0f);
					//调用Parameter_Set.c的Write_Data_To_Json接口将FlashInfo.HMileage写入json文件中
					Write_Data_To_Json(CONFIG_FILE_PATH, "HMileage", FlashInfo.HMileage);						
					// upFlashinfo_data((unsigned char*)&FlashInfo.HMileage-(unsigned char*)&FlashInfo.MakeTime,(unsigned char*)&FlashInfo.HMileage,sizeof(FlashInfo.HMileage));
					RamData.h_run_s_commd = 0;
					motor_run.run_begin = order_stop;						
					pthread_mutex_lock(&RamData_mutex);
					CopyRam(RamData.TP_end_id,RamData.TP_target_point,3);
					RamData.taskResult = 0;
					RamData.trajectory_active = 0;
					if (RamData.run_mode == 1 && !RamData.encode_adjust_flag && !RamData.encode_adjust_flagH)
					    RssiRequestSample(RamData.TP_target_point[0], RamData.TP_target_point[1], RamData.TP_target_point[2]);
					pthread_mutex_unlock(&RamData_mutex);
					WCS_Ack(0);		
                    if(RamData.encode_adjust_flag || RamData.encode_adjust_flagH)
                    {
                        RamData.encode_adjust_flag = 0;
                        RamData.encode_adjust_flagH = 0;
                        return;
                    }
					motor_clear_count(HrunID); 
					LOG_INFO("完成任务：任务号=%d",RamData.taskNo);			
                   
				}                 
			}else if((g_IO.CrossLeft == postion_touch_on) && (g_IO.CrossRight == postion_touch_off))
			{
				#ifdef DEGUG_PRINTF   
				LOG_DEBUG("motor.c-Motor_RunH_location g_IO.CrossLeft == postion_touch_on\n");
				#endif
				if(motor_run.run_zero_t != 2)
				{
					motor_run.first_into_location = 0;
					if(++motor_run.run_zero_times<3)
					{
						Motor_RunH_stop();
						CANsend.flag = 0;
						return;
					}
				}
				motor_run.run_zero_times = 0;
				motor_run.run_zero_t = 2;
				CANsend.flag = 0;
				motor_run.run_endTm = 0;
				if(motor_run.first_into_location != 1) Motor_RunH_Low(2);
				
			}else if((g_IO.CrossLeft == postion_touch_off) && (g_IO.CrossRight == postion_touch_on))
			{
				#ifdef DEGUG_PRINTF   
				LOG_DEBUG("motor.c-Motor_RunH_location g_IO.CrossLeft == postion_touch_on\n");
				#endif				
				if(motor_run.run_zero_t != 1)
				{
					motor_run.first_into_location = 0;
					if(++motor_run.run_zero_times<3)
					{
						Motor_RunH_stop();
						CANsend.flag = 0;
						return;
					}
				}
				motor_run.run_zero_times = 0;
				motor_run.run_zero_t = 1;
				CANsend.flag = 0;
				motor_run.run_endTm = 0;
				if(motor_run.first_into_location != 1) Motor_RunH_Low(1);
			}else if((g_IO.CrossLeft == postion_touch_off) && (g_IO.CrossRight == postion_touch_off))
			{
				if(fabs(g_can_data.Hrun)>(fabs(RamData.h_run_s_commd)+150)) //两个光电都没触发，编码器值大于上位值+100，反向找点，避免撞货
				{
					// if(scan.encode_check_state == 0) //无纠偏时才反向
					if(1)
					{
						if(RamData.h_run_s_commd > 0) //反向走
						{
							if(motor_run.run_zero_t != 2)
							{							
								if(++motor_run.run_zero_times<3)
								{
									Motor_RunZ_stop();
									CANsend.flag = 0;
									return;										
								}
							}
							motor_run.run_zero_times = 0;								
							Motor_RunH_Low(2);	
							motor_run.run_zero_t = 2;
						}else{
							if(motor_run.run_zero_t != 1)
							{							
								if(++motor_run.run_zero_times<3)
								{
									Motor_RunZ_stop();
									CANsend.flag = 0;
									return;										
								}
							}
							motor_run.run_zero_times = 0;											
							Motor_RunH_Low(1);	
							motor_run.run_zero_t = 1;
						}			
					}						
				}else if(fabs(g_can_data.Zrun)<=fabs(RamData.h_run_s_commd)) //两个光电都没触发，编码器值小于上位距离值，正常向前找点
				{						
//							if(motor_run.run_zero_t == 1) 
//							{
//								Motor_RunZ_Low(1);
//								
//							}else if(motor_run.run_zero_t == 2)
//							{
//								Motor_RunZ_Low(2);	
//							}
				}					
			}
			
			if(++motor_run.RunGoZeroTm >= 400) //20s
			{
				motor_run.RunGoZeroTm = 0;
				motor_run.run_endTm = 0;
				Motor_RunH_stop();
				CANsend.flag = 0;
				Err_Dingweiovertm = 1; //定位超时
                  //Err_Dingwei = 1; //直行定位完成未检测到定位点
				Err_HDingwei = 1;	//横行定位完成未检测到定位点
				RamData.err_total = 1;
				Alarm_state = 1;
				motor_run.run_begin = order_stop;
				WCS_Ack(1);

			}
		}else //if(g_can_data.Zrun > (Run.run_s_commd + Zrun_StopL - Zrun_StartL)) //超过目标位移100未找到光电
		{
            motor_run.RunGoZeroTm = 0;
			motor_run.run_endTm = 0;
			Motor_RunH_stop();
			CANsend.flag = 0;
			Err_Dingweiovertm = 1; //定位超时
            LOG_ERROR("定位时编码器值不在终点范围内");
			RamData.err_total = 1;
			Alarm_state = 1;
			motor_run.run_begin = order_stop;
			WCS_Ack(1);
		}
	}
}


//-----------------------------------------------顶升电机动作-------------------------------------------------//
unsigned char jack_F_tm = 0;
unsigned char jack_B_tm = 0;
unsigned char FD_tm = 0;
unsigned char FD_flag = 0;
unsigned char jack_M_tm = 0;
#define HALFDISTANCE 350000 //顶升半程脉冲数

//#define two_jack_sensor         0   //               1-直行位置有接近开关，直行位置作原点
//#define straight_sensor         1   //横行位置作原点，1-直行位置有光电，走速度模式 0-直行位置无光电，走位置模式


#if two_jack_sensor   //1-中间加顶升接近开关，中间位置作原点

unsigned char motor_jacking_init(void)//顶升电机初始化-找原点    1.速度模式往下走    2.原点定位1负限位模式：下限为光电信号需接入驱动器Din
{
	if(RamData.jack_location==7 || RamData.jack_location==8 || RamData.jack_location==9) RamData.jack_location = 0;
	
    if(g_IO.Rise_F_D == 1 && ++FD_tm < 3)
    {
        motor_stop(2,0x600+Jack_ID);
        FD_flag = 1;
        return 0;
    }
    if(g_can_data.Jack > 650000) 
    {
        FD_flag = 0;
        FD_tm = 0;
    }

	if((Rise_F_M == 1) && (jack_M_tm>6))
	{		
		if(fabs(g_can_data.Jack) < 10 && (g_can_data.JackV==0))
		{
            motor_enble(0,0x600+Jack_ID); //去使能
            motor_run.enable_state = 0;            
			RamData.jack_dir = 2;  
            RamData.jack_location = 0;
            RamData.jack_init_flag = 1;
			show_data[17] = 0;
			CANsend.flag = 0;
            FD_flag = 0;
            FD_tm = 0;
			return 1;
		}else{
			motor_clear_count(0x600+Jack_ID);//设为原点
		}
	}	
	
	if(Rise_F_M == 1)
	{
		if(++jack_M_tm>=1)
		{	
			motor_stop(2,0x600+Jack_ID);			
		}
	}else{
		jack_M_tm = 0; 	
        if(FD_flag == 1)
        {
            motor_jog(300000,0x600+Jack_ID); //30*60转/分钟
        }else
        {
            motor_jog(-300000,0x600+Jack_ID); //30*60转/分钟
        }
		
		show_data[17] = 1;	//网页举升初始化颜色
	}	
	
	return 0;
}


void motor_jacking_go_up(void)//顶升电机向上走，找原点越过下限为接近开关时，向上恢复
{	
	//运动距离大于40万个脉冲，停
	if(fabs(g_can_data.Jack) > HALFDISTANCE)
	{
		motor_stop(2,0x600+Jack_ID);			
	}else{
	//往上动
		motor_jog(100000,0x600+Jack_ID); //10*60 = 600转/分钟
		RamData.jack_location = 0;
		RamData.jack_dir = 0;
        if(RamData.jack_init_flag != 1)
        {
            //Err_jack_init = 1;
            Alarm_state = 1;
            motor_run.run_begin = order_stop;
            WCS_Ack(1);  
        }
	}

	return ;
}

unsigned char motor_jacking_cross(void)//切换至横行
{
//	if(RamData.jack_dir == 0)
//	{			
////		motor_jacking_init();	//初始化	
//		return 0;
//	}
	if(RamData.jack_dir == 1)
    {
        RamData.jack_location = 0;
        return 1;
    }

    if(RamData.jack_init_flag != 1)
    {
        //Err_jack_init = 1;
        Alarm_state = 1;
        motor_run.run_begin = order_stop;
        WCS_Ack(1);  
//        return 0;        
    }
    
	//每次横行找原点
	if(motor_run.enable_state == 0)
	{
		motor_enble(1,0x600+Jack_ID); //使能
		if(++motor_run.jack_break_tm>10) //使能后延时500ms再松刹车
		{
			motor_run.jack_break_tm = 0;
			motor_run.enable_state = 1;
		}else
		{
			return 0;
		}
	}	
	
	
	if((g_IO.Rise_F_D == 1) && (jack_F_tm>5))
	{		
//		if((fabs(g_can_data.Jack) < 10) && (g_can_data.JackV==0))
		{
			if(RamData.jack_dir != 1)
			{
				if(RamData.P_count == 1) //直行切横行
				{
					FlashInfo.runZ_down++;
					Write_Data_To_Json(CONFIG_FILE_PATH, "runZ_down", FlashInfo.runZ_down);	
					// upFlashinfo_data((unsigned char*)&FlashInfo.runZ_down-(unsigned char*)&FlashInfo.MakeTime,(unsigned char*)&FlashInfo.runZ_down,sizeof(FlashInfo.runZ_down));
				}else if(RamData.P_count == 2) //举起切横行
				{
					FlashInfo.runH_keep++;
					Write_Data_To_Json(CONFIG_FILE_PATH, "runZ_down", FlashInfo.runH_keep);	
					// upFlashinfo_data((unsigned char*)&FlashInfo.runH_keep-(unsigned char*)&FlashInfo.MakeTime,(unsigned char*)&FlashInfo.runH_keep,sizeof(FlashInfo.runH_keep));
				}	
			}
//            motor_enble(0,0x600+Jack_ID); //去使能
//            motor_run.enable_state = 0;							
			motor_run.jack_break_tm = 0;
            if(RamData.jack_init_flag == 1) //初始化过，到横行，正常常量
            {
                RamData.jack_dir = 1;	
                RamData.jack_location = 0;
            }else
            {            
                RamData.jack_location = 7;  //未初始化过到横行，闪烁提示
                RamData.jack_dir = 0;	
            }
			
			show_data[17] = 0;
			CANsend.flag = 0;			
			return 1;
		}
//        else
        {
//			motor_clear_count(0x600+Jack_ID);//设为原点			
		}
	}

	
	
	if(g_IO.Rise_F_D == 1)
	{
		if(++jack_F_tm>=1)
		{	
			motor_stop(2,JackID);			
		}
	}else
	{
		jack_F_tm = 0; 		
		motor_jog(-300000,0x600+Jack_ID); //30*60 = 1800转/分钟
		
	//////////////记录举升切换次数//////////////////////
		if(RamData.jack_dir == 2) //直行切横行   RamData.P_count
		{ 
			RamData.P_count = 1;
			
		}else if(RamData.jack_dir == 3) //举起切横行
		{ 
			RamData.P_count = 2;
		}			
	////////////////////////////////////////////////////
		RamData.jack_dir = 5;
	}	
				
	return 0;
}


//num == 0:单纯切换成标准行走状态
//num == 1：标准行走或顶起状态
unsigned char motor_jacking_front(unsigned char num)
{
//	unsigned int Jack_Z_Plus = (unsigned int)(FlashInfo.flex_SD*10000); //直行脉冲数
	if(num == 1)
	{
		if(RamData.jack_dir == 3)	//顶升电机位于取货位置
		{			
			return 1;
		}
	}
	if(RamData.jack_dir == 0)
	{			
		motor_jacking_init();	//初始化	
		return 0;
	}
	if(RamData.jack_dir == 2)
	{
		RamData.jack_location = 0;
		return 1;
	}
	
    if(RamData.jack_dir == 3 || RamData.jack_dir == 6)
    {
        if(g_IO.Rise_F_D == 1) //下光电触发,中间没停
        {
            if(++jack_F_tm>=1)
            {	
                motor_stop(2,JackID);	
                //Err_jackdown = 1;
                Alarm_state = 1;
                motor_run.run_begin = order_stop;
                WCS_Ack(1);  
                return 0;
            }
        }
    }
    
    
    
    
//    if(RamData.jack_dir != 1)
//    {
        if(motor_run.enable_state == 0)
        {
            motor_enble(1,0x600+Jack_ID);  //使能
            if(++motor_run.jack_break_tm>10) //使能后延时500ms再松刹车
            {
                motor_run.jack_break_tm = 0;
                motor_run.enable_state = 1;
            }else{
                return 0;
            }
        }
//    }
	
	if((Rise_F_M == 1) && (jack_M_tm>5))
	{		        
		if((fabs(g_can_data.Jack) < 10) && (g_can_data.JackV==0))
		{
			if(RamData.jack_dir != 2)
			{
				if(RamData.P_count == 3) //横行切直行
				{
					FlashInfo.runZ_down++;
					Write_Data_To_Json(CONFIG_FILE_PATH, "runZ_down", FlashInfo.runZ_down);	
					// upFlashinfo_data((unsigned char*)&FlashInfo.runZ_down-(unsigned char*)&FlashInfo.MakeTime,(unsigned char*)&FlashInfo.runZ_down,sizeof(FlashInfo.runZ_down));
				}else if(RamData.P_count == 4) //举起切直行
				{
					FlashInfo.runZ_keep++;
					Write_Data_To_Json(CONFIG_FILE_PATH, "runZ_keep", FlashInfo.runZ_keep);	
					// upFlashinfo_data((unsigned char*)&FlashInfo.runZ_keep-(unsigned char*)&FlashInfo.MakeTime,(unsigned char*)&FlashInfo.runZ_keep,sizeof(FlashInfo.runZ_keep));
				}	
			}
			RamData.jack_dir = 2;
            RamData.jack_location = 0;
            RamData.jack_init_flag = 1;
			motor_run.jack_break_tm = 0;
//			motor_run.enable_state = 0;		
			CANsend.flag = 0;
			return 1;
		}else{
			motor_clear_count(0x600+Jack_ID);//设为原点			
		}
	}

	
	
	if(Rise_F_M == 1)
	{
		if(++jack_M_tm>1)
		{	
			motor_stop(2,JackID);			
		}
	}else
	{
		jack_M_tm = 0;
        
//        motor_ModeOne(0,0,0,0,0x600+Jack_ID);
        if(RamData.jack_dir == 1 || RamData.jack_dir == 5)
        {
            motor_jog(200000,0x600+Jack_ID); //30*60 = 1800转/分钟
        }else if(RamData.jack_dir == 3 || RamData.jack_dir == 6)
        {
            motor_jog(-200000,0x600+Jack_ID); //30*60 = 1800转/分钟
        }
		
		//*********记录举升运动次数用**********//
		if(RamData.jack_dir == 1) //横行切直行   RamData.P_count
		{ 
			RamData.P_count = 3;
			
		}else if(RamData.jack_dir == 3) //举起切直行
		{ 
			RamData.P_count = 4;
		}			
		//*************************************//
		if(RamData.jack_dir == 1)
        {
            RamData.jack_dir = 5;
        }else if(RamData.jack_dir == 3)
        {
            RamData.jack_dir = 6;
        }
        RamData.jack_location = 0;
	}	     
     
	return 0;
	
}


unsigned char motor_jacking_put(void)
{
	unsigned int Jack_J_Plus = (unsigned int)(FlashInfo.flex_SD_put*10000); 

	if(RamData.jack_dir == 3)
	{
		RamData.jack_location = 0;
		return 1;
	}
	if(RamData.jack_dir == 0)  return 0;
    if(RamData.jack_init_flag != 1)
    {
        //Err_jack_init = 1;
        Alarm_state = 1;
        motor_run.run_begin = order_stop;
        WCS_Ack(1);  
        return 0;        
    }
	
//    if(RamData.jack_dir != 1)
    {
        if(motor_run.enable_state == 0)
        {
            motor_enble(1,0x600+Jack_ID); //使能
            if(++motor_run.jack_break_tm>12) //使能后延时500ms再松刹车
            {
                motor_run.jack_break_tm = 0;
                motor_run.enable_state = 1;
            }else{
                return 0;
            }
        }	
    }
		if((RamData.LS_jackstate[1]&0x04) && (fabs(g_can_data.Jack-Jack_J_Plus)<5000) && (g_can_data.JackV==0) )
		{
			motor_enble(0,0x600+Jack_ID); //去使能
			if(++motor_run.jack_break_tm>10) //刹车后延时250ms再去使能
			{
				if(RamData.jack_dir != 3)
				{
					if(RamData.P_count == 5) //横行切举起
					{
						FlashInfo.runH_keep++;
						Write_Data_To_Json(CONFIG_FILE_PATH, "runH_keep", FlashInfo.runH_keep);	
						// upFlashinfo_data((unsigned char*)&FlashInfo.runH_keep-(unsigned char*)&FlashInfo.MakeTime,(unsigned char*)&FlashInfo.runH_keep,sizeof(FlashInfo.runH_keep));
					}else if(RamData.P_count == 6) //直行切举起
					{
						FlashInfo.runZ_keep++;
						Write_Data_To_Json(CONFIG_FILE_PATH, "runZ_keep", FlashInfo.runZ_keep);	
						// upFlashinfo_data((unsigned char*)&FlashInfo.runZ_keep-(unsigned char*)&FlashInfo.MakeTime,(unsigned char*)&FlashInfo.runZ_keep,sizeof(FlashInfo.runZ_keep));
					}	
				}				
				
				motor_run.jack_break_tm = 0;
				RamData.jack_dir = 3;
                RamData.jack_location = 0;
				motor_run.enable_state = 0;	
				CANsend.flag = 0;
				return 1;
			}
		}else
		{
			motor_ModeOne(0,0,0,Jack_J_Plus,0x600+Jack_ID);
			//*********记录举升运动次数用**********//
			if(RamData.jack_dir == 1) //横行切举起   RamData.P_count
			{ 
				RamData.P_count = 5;
				
			}else if(RamData.jack_dir == 2) //直行切举起
			{ 
				RamData.P_count = 6;
			}			
			//*************************************//					
			RamData.jack_dir = 6;	
            RamData.jack_location = 0;            
		}

	return 0;
}



#else  //顶升横行原点
unsigned char motor_jacking_init(void)//顶升电机初始化-找原点    1.速度模式往下走    2.原点定位1负限位模式：下限为光电信号需接入驱动器Din
{
	if(RamData.jack_location==7 || RamData.jack_location==8 || RamData.jack_location==9) RamData.jack_location = 0;
	
	if((g_IO.Rise_F_D == 1) && (jack_F_tm>6))
	{		
		if(fabs(g_can_data.Jack) < 10 && (g_can_data.JackV==0))
		{
            motor_enble(0,0x600+Jack_ID); //去使能
            motor_run.enable_state = 0;            
			RamData.jack_dir = 1;	
            RamData.jack_init_flag = 1;
			// show_data[17] = 0;
			CANsend.flag = 0;
			return 1;
		}else{
			motor_clear_count(0x600+Jack_ID);//设为原点
		}
	}	
	
	if(g_IO.Rise_F_D == 1)
	{
		if(++jack_F_tm>=1)
		{	
			motor_stop(2,0x600+Jack_ID);			
		}
	}else{
		jack_F_tm = 0; 		
		motor_jog(-300000,0x600+Jack_ID); //30*60转/分钟
		// show_data[17] = 1;	//网页举升初始化颜色
	}	
	
	return 0;
}


void motor_jacking_go_up(void)//顶升电机向上走，找原点越过下限为接近开关时，向上恢复
{	
	//运动距离大于40万个脉冲，停
	if(fabs(g_can_data.Jack) > HALFDISTANCE)
	{
		motor_stop(2,0x600+Jack_ID);			
	}else{
	//往上动
		motor_jog(100000,0x600+Jack_ID); //10*60 = 600转/分钟
		RamData.jack_location = 0;
		RamData.jack_dir = 5;	
	}

	return ;
}


unsigned char motor_jacking_cross(void)//切换至横行
{
	if(RamData.jack_dir == 0)
	{			
		motor_jacking_init();	//初始化	
		return 0;
	}
	if(RamData.jack_dir == 1)
	{
		RamData.jack_location = 0;
		return 1;
	}

	//每次横行找原点
	if(motor_run.enable_state == 0)
	{
		motor_enble(1,0x600+Jack_ID); //使能
//		if(++motor_run.jack_break_tm>10) //使能后延时500ms再松刹车
        if(++motor_run.jack_break_tm>5) //使能后延时250ms再松刹车
		{
			motor_run.jack_break_tm = 0;
			motor_run.enable_state = 1;
		}else
		{
			return 0;
		}
	}	
	
	
	if((g_IO.Rise_F_D == 1) && (jack_F_tm>5))
	{		
		if((fabs(g_can_data.Jack) < 10) && (g_can_data.JackV==0))
		{
			if(RamData.jack_dir != 1)
			{
				if(RamData.P_count == 1) //直行切横行
				{
					FlashInfo.runZ_down++;
					Write_Data_To_Json(CONFIG_FILE_PATH, "runZ_down", FlashInfo.runZ_down);	
					// upFlashinfo_data((unsigned char*)&FlashInfo.runZ_down-(unsigned char*)&FlashInfo.MakeTime,(unsigned char*)&FlashInfo.runZ_down,sizeof(FlashInfo.runZ_down));
				}else if(RamData.P_count == 2) //举起切横行
				{
					FlashInfo.runH_keep++;
					Write_Data_To_Json(CONFIG_FILE_PATH, "runH_keep", FlashInfo.runH_keep);	
					// upFlashinfo_data((unsigned char*)&FlashInfo.runH_keep-(unsigned char*)&FlashInfo.MakeTime,(unsigned char*)&FlashInfo.runH_keep,sizeof(FlashInfo.runH_keep));
				}	
			}
            // 对齐 shuttle-本地任务-vis：横行到位后保持使能，避免频繁断使能触发抱闸/驱动器异常
            // motor_enble(0,0x600+Jack_ID); //去使能
            // motor_run.enable_state = 0;
			RamData.jack_dir = 1;		
            RamData.jack_init_flag = 1;
			motor_run.jack_break_tm = 0;
			
			// show_data[17] = 0;
			CANsend.flag = 0;			
			return 1;
		}else{
			motor_clear_count(0x600+Jack_ID);//设为原点			
		}
	}

	
	
	if(g_IO.Rise_F_D == 1)
	{
		if(++jack_F_tm>=1)
		{	
			motor_stop(2,JackID);			
		}
	}else
	{
		jack_F_tm = 0; 		
		// motor_jog(-300000,0x600+Jack_ID); //30*60 = 1800转/分钟
		motor_jog(-200000,0x600+Jack_ID); //对齐 shuttle-本地任务-vis：1200转/分钟平稳找下限位
	//////////////记录举升切换次数//////////////////////
		if(RamData.jack_dir == 2) //直行切横行   RamData.P_count
		{ 
			RamData.P_count = 1;
			
		}else if(RamData.jack_dir == 3) //举起切横行
		{ 
			RamData.P_count = 2;
		}			
	////////////////////////////////////////////////////
		RamData.jack_dir = 6;
	}	
				
	return 0;
}

#if straight_sensor  //直行位置有接近开关，速度模式走
//num == 0:单纯切换成标准行走状态
//num == 1：标准行走或顶起状态
unsigned char motor_jacking_front(unsigned char num)
{
//	unsigned int Jack_Z_Plus = (unsigned int)(FlashInfo.flex_SD*10000); //直行脉冲数
	if(num == 1)
	{
		if(RamData.jack_dir == 3)	//顶升电机位于取货位置
		{			
			return 1;
		}
	}
	if(RamData.jack_dir == 0)
	{			        
		return 0;
	}
	if(RamData.jack_dir == 2)
	{
		RamData.jack_location = 0;
		return 1;
	}
	
    if(RamData.jack_dir == 3 || RamData.jack_dir == 6)
    {
        if(g_IO.Rise_F_D == 1) //下光电触发,中间没停
        {
            if(++jack_F_tm>=1)
            {	
                motor_stop(2,JackID);	
                //Err_jackdown = 1;
                Alarm_state = 1;
                motor_run.run_begin = order_stop;
                WCS_Ack(1);  
                return 0;
            }
        }
    }
    
    
    
    
//    if(RamData.jack_dir != 1)
//    {
        if(motor_run.enable_state == 0)
        {
            motor_enble(1,0x600+Jack_ID);  //使能
            if(++motor_run.jack_break_tm>10) //使能后延时500ms再松刹车
            {
                motor_run.jack_break_tm = 0;
                motor_run.enable_state = 1;
            }else{
                return 0;
            }
        }
//    }
	
	if((g_IO.Rise_F_M == 1) && (jack_M_tm>5))
	{		        
//		if((fabs(g_can_data.Jack) < 10) && (g_can_data.JackV==0))
		{
			if(RamData.jack_dir != 2)
			{
				if(RamData.P_count == 3) //横行切直行
				{
					FlashInfo.runZ_down++;
					Write_Data_To_Json(CONFIG_FILE_PATH, "runZ_down", FlashInfo.runZ_down);	
					// upFlashinfo_data((unsigned char*)&FlashInfo.runZ_down-(unsigned char*)&FlashInfo.MakeTime,(unsigned char*)&FlashInfo.runZ_down,sizeof(FlashInfo.runZ_down));
				}else if(RamData.P_count == 4) //举起切直行
				{
					FlashInfo.runZ_keep++;
					Write_Data_To_Json(CONFIG_FILE_PATH, "runZ_keep", FlashInfo.runZ_keep);	
					// upFlashinfo_data((unsigned char*)&FlashInfo.runZ_keep-(unsigned char*)&FlashInfo.MakeTime,(unsigned char*)&FlashInfo.runZ_keep,sizeof(FlashInfo.runZ_keep));
				}	
			}
			RamData.jack_dir = 2;
            RamData.jack_location = 0;
            RamData.jack_init_flag = 1;
			motor_run.jack_break_tm = 0;
//			motor_run.enable_state = 0;		
			CANsend.flag = 0;
			return 1;
		}
//        else
        {        
//			motor_clear_count(0x600+Jack_ID);//设为原点			
		}
	}

	
	
	if(g_IO.Rise_F_M == 1)
	{
		if(++jack_M_tm>=1)
		{	
			motor_stop(2,JackID);			
		}
	}else
	{
		jack_M_tm = 0;
        
//        motor_ModeOne(0,0,0,0,0x600+Jack_ID);
        if(RamData.jack_dir == 1 || RamData.jack_dir == 5)
        {
            motor_jog(300000,0x600+Jack_ID); //30*60 = 1800转/分钟
        }else if(RamData.jack_dir == 3 ||  RamData.jack_dir == 6)
        {
            motor_jog(-300000,0x600+Jack_ID); //30*60 = 1800转/分钟
        }
		
		//*********记录举升运动次数用**********//
		if(RamData.jack_dir == 1) //横行切直行   RamData.P_count
		{ 
			RamData.P_count = 3;
			
		}else if(RamData.jack_dir == 3) //举起切直行
		{ 
			RamData.P_count = 4;
		}			
		//*************************************//
		if(RamData.jack_dir == 1)
        {
            RamData.jack_dir = 5;
        }else if(RamData.jack_dir == 3)
        {
            RamData.jack_dir = 6;
        }
        RamData.jack_location = 0;
	}	     
     
	return 0;
	
}

#else //直行位置无接近开关，位置模式走

//num == 0:单纯切换成标准行走状态
//num == 1：标准行走或顶起状态
unsigned char motor_jacking_front(unsigned char num)
{
	unsigned int Jack_Z_Plus = (unsigned int)(FlashInfo.flex_SD*10000); //直行脉冲数
	if(num == 1)
	{
		if(RamData.jack_dir == 3)	//顶升电机位于取货位置
		{			
			return 1;
		}
	}

	if(RamData.jack_dir == 2)  return 1;
	if(RamData.jack_dir == 0)  return 0;
	
//    if(RamData.jack_dir != 1)
//    {
        if(motor_run.enable_state == 0)
        {
            motor_enble(1,0x600+Jack_ID);  //使能
//            if(++motor_run.jack_break_tm>12) //使能后延时500ms再松刹车
            if(++motor_run.jack_break_tm>10)
            {
                motor_run.jack_break_tm = 0;
                motor_run.enable_state = 1;
            }else{
                return 0;
            }
        }
//    }


//	LOG_DEBUG("reach=%d g_can_data.Jack=%d FlashInfo.flex_SD=%d jack-plus=%d \r\n",g_can_data.JackReachPosition,g_can_data.Jack, FlashInfo.flex_SD,fabs(g_can_data.Jack-Jack_Z_Plus));
//	if((RamData.LS_jackstate[1]&0x04) && (fabs(g_can_data.Jack-Jack_Z_Plus)<5000) && (g_can_data.JackV==0) )
	if((g_can_data.JackReachPosition) && (fabs(g_can_data.Jack-Jack_Z_Plus)<5000) )	
    {
		motor_enble(0,0x600+Jack_ID); //去使能
//		LOG_DEBUG("/////////////////\n");
//		if(++motor_run.jack_break_tm>10) //刹车后延时250ms再去使能
        if(++motor_run.jack_break_tm>5) //对齐 shuttle-本地任务-vis：去使能后延时250ms待抱闸锁紧
		{
			if(RamData.jack_dir != 2)
			{
				if(RamData.P_count == 3) //横行切直行
				{
					// FlashInfo.runZ_down++;
					// upFlashinfo_data((unsigned char*)&FlashInfo.runZ_down-(unsigned char*)&FlashInfo.MakeTime,(unsigned char*)&FlashInfo.runZ_down,sizeof(FlashInfo.runZ_down));
				}else if(RamData.P_count == 4) //举起切直行
				{
					// FlashInfo.runZ_keep++;
					// upFlashinfo_data((unsigned char*)&FlashInfo.runZ_keep-(unsigned char*)&FlashInfo.MakeTime,(unsigned char*)&FlashInfo.runZ_keep,sizeof(FlashInfo.runZ_keep));
				}	
			}
			RamData.jack_dir = 2;
			motor_run.jack_break_tm = 0;
			motor_run.enable_state = 0;		
			CANsend.flag = 0;
			return 1;
		}		

	}else
	{		
		//*********记录举升运动次数用**********//
		if(RamData.jack_dir == 1) //横行切直行   RamData.P_count
		{ 
			RamData.P_count = 3;
			
		}else if(RamData.jack_dir == 3) //举起切直行
		{ 
			RamData.P_count = 4;
		}			
		//*************************************//
		motor_ModeOne(0,0,0,Jack_Z_Plus,0x600+Jack_ID);
		RamData.jack_dir = 4;
	}
	return 0;
	
}

#endif



unsigned char motor_jacking_put(void)
{
	unsigned int Jack_J_Plus = (unsigned int)(FlashInfo.flex_SD_put*10000); //直行脉冲数

	if(RamData.jack_dir == 3)
	{
		RamData.jack_location = 0;
		return 1;
	}
	if(RamData.jack_dir == 0)  return 0;
	
//    if(RamData.jack_dir != 1)
    {
        if(motor_run.enable_state == 0)
        {
            motor_enble(1,0x600+Jack_ID); //使能
            if(++motor_run.jack_break_tm>12) //使能后延时500ms再松刹车
            {
                motor_run.jack_break_tm = 0;
                motor_run.enable_state = 1;
            }else{
                return 0;
            }
        }	
    }
		if((g_can_data.JackReachPosition) && (fabs(g_can_data.Jack-Jack_J_Plus)<5000) && (g_can_data.JackV==0) )
		{
			motor_enble(0,0x600+Jack_ID); //去使能
			if(++motor_run.jack_break_tm>10) //对齐 shuttle-本地任务-vis：去使能后延时500ms待抱闸锁紧
			{
				if(RamData.jack_dir != 3)
				{
					if(RamData.P_count == 5) //横行切举起
					{
						FlashInfo.runH_keep++;
						Write_Data_To_Json(CONFIG_FILE_PATH, "runH_keep", FlashInfo.runH_keep);	
						// upFlashinfo_data((unsigned char*)&FlashInfo.runH_keep-(unsigned char*)&FlashInfo.MakeTime,(unsigned char*)&FlashInfo.runH_keep,sizeof(FlashInfo.runH_keep));
					}else if(RamData.P_count == 6) //直行切举起
					{
						FlashInfo.runZ_keep++;
						Write_Data_To_Json(CONFIG_FILE_PATH, "runZ_keep", FlashInfo.runZ_keep);	
						// upFlashinfo_data((unsigned char*)&FlashInfo.runZ_keep-(unsigned char*)&FlashInfo.MakeTime,(unsigned char*)&FlashInfo.runZ_keep,sizeof(FlashInfo.runZ_keep));
					}	
				}				
				
				motor_run.jack_break_tm = 0;
				RamData.jack_dir = 3;
				motor_run.enable_state = 0;	
				CANsend.flag = 0;
				return 1;
			}
		}else
		{
			//*********记录举升运动次数用**********//
			if(RamData.jack_dir == 1) //横行切举起   RamData.P_count
			{ 
				RamData.P_count = 5;
				
			}else if(RamData.jack_dir == 2) //直行切举起
			{ 
				RamData.P_count = 6;
			}			
			//*************************************//	
			motor_ModeOne(0,0,0,Jack_J_Plus,0x600+Jack_ID);				
			RamData.jack_dir = 6;			
		}

	return 0;
}
#endif

void motor_jack_run(unsigned char mode)
{
	if(mode == 0)//降到最低，标准横行
	{
		motor_jacking_cross();
	}else if(mode == 1)//标准直行
	{
		motor_jacking_front(0);
	}else if(mode == 2)//顶起货物状态
	{
		motor_jacking_put();
	}
}



#define MUTI_PALLET_TYPE 1

// 顶升动作确认成功后，统一提交任务结果、真实载货状态及 PES 本地 CSV 缓存。
static void CompleteJackTask(unsigned char confirmed_hasrack)
{
	unsigned char task_source = 0;
	unsigned char px = 0, py = 0, pz = 0;

	pthread_mutex_lock(&RamData_mutex);
	RamData.hasrack = confirmed_hasrack;
	RamData.taskResult = 0;
	RamData.HeartAck = 1;
	RamData.run_begin = order_stop;
	RamData.jack_pick_put = 0;
	RamData.trajectory_active = 0;
	task_source = RamData.task_source;
	px = RamData.TP_target_point[0];
	py = RamData.TP_target_point[1];
	pz = RamData.TP_target_point[2];
	if (task_source == SHUTTLE_TASK_SOURCE_PES)
	{
		RamData.pes_taskResult = 0;
		RamData.pes_HeartAck = 1;
	}
	pthread_mutex_unlock(&RamData_mutex);
	motor_run.run_begin = order_stop;
	if (task_source == SHUTTLE_TASK_SOURCE_PES && px > 0 && py > 0 && pz > 0)
	{
		// PES 取/放货完成后由 PES 自行写库，车端只顺手更新本地 CSV 缓存。
		PositionDataRecordPesAction(px, py, pz, confirmed_hasrack == 1 ? 1 : 0);
	}
}

// 取货光电确认失败：保持原载货状态，并明确结束为失败任务。
static void FailPickupTask(void)
{
	pthread_mutex_lock(&RamData_mutex);
	Err_takerack = 1;
	RamData.err_total = 1;
	RamData.taskResult = 0x03;
	RamData.palletSensorState = 3;
	RamData.run_begin = order_stop;
	RamData.jack_pick_put = 0;
	RamData.trajectory_active = 0;
	if (RamData.task_source == SHUTTLE_TASK_SOURCE_PES)
	{
		RamData.pes_taskResult = 0x03;
	}
	pthread_mutex_unlock(&RamData_mutex);
	motor_run.run_begin = order_stop;
	WCS_Ack(1);
}

void jack_task(void)
{
	//------------step1 检查是否有货
	if(RamData.jack_pick_put == 3)//取货
	{
#if MUTI_PALLET_TYPE == 1   //大小托盘混用
		unsigned char jack_finished = 0;

		if(RamData.jack_dir == 2 || RamData.jack_dir == 3) //到位光电未触发，报警
		{
			if((g_IO.Front_thing != 1) && (g_IO.Back_thing != 1))
			{
				FailPickupTask();
				return;	
			}				
		}
		
		if(1 == motor_jacking_put())//顶起
			jack_finished = 1;
#else   //大托盘
        take_thing_auto_adjust();
#endif
		pthread_mutex_lock(&RamData_mutex);
		if((g_IO.Front_thing == 1) && (g_IO.Back_thing == 1)) //两个光电都触发
		{
			RamData.palletSensorState = 0;
			
		}else if(g_IO.Front_thing == 1 ) //只有前触发
		{
			RamData.palletSensorState = 1;
			
		}else if(g_IO.Back_thing == 1 )//后触发、层间线阻挡在车后侧
		{
			RamData.palletSensorState = 2;
		}else //都不触发
		{
			RamData.palletSensorState = 3;
			pthread_mutex_unlock(&RamData_mutex);
			if(RamData.jack_dir == 2 || RamData.jack_dir == 3)
			{
				FailPickupTask();
				return;					
			}
			return;
		}
		pthread_mutex_unlock(&RamData_mutex);

#if MUTI_PALLET_TYPE == 1
		if(jack_finished)
		{		
			FlashInfo.flex_num++;
			Write_Data_To_Json(CONFIG_FILE_PATH, "flex_num", FlashInfo.flex_num);	
			CompleteJackTask(1);
			if(FlashInfo.TCP_UDP_type == 2) WCS_Ack(0);
			LOG_INFO("完成任务：任务号=%d",RamData.taskNo);			
		}
#endif
		
	}else if(RamData.jack_pick_put == 4)//放下
	{
		if(1 == motor_jacking_front(0))//顶升电机，回到直行状态
		{
			FlashInfo.flex_num++;
			Write_Data_To_Json(CONFIG_FILE_PATH, "flex_num", FlashInfo.flex_num);	
			CompleteJackTask(0);
			if(FlashInfo.TCP_UDP_type == 2) WCS_Ack(0);
			LOG_INFO("完成任务：任务号=%d",RamData.taskNo);			
		}
	}
}


//提升机检测
//ret: 	0-不进提升机
//      1-将向前进提升机
//		2-将向后进提升机
static unsigned char ElevatorDetection(float run_s_commd)
{
	unsigned char i = 0;
	unsigned char ret = 0;
	unsigned char TSJlen = 0;
	static unsigned char arryE[][2]={{9,28},{9,25}}; //提升机坐标	


	TSJlen = sizeof(arryE)/sizeof(arryE[0]);	
	for(i = 0; i < TSJlen; i++)
	{	
		if(StrCmp(RamData.TP_end_id,&arryE[i][0],2) == 0) //终点为提升机
		{
			if(run_s_commd<0)
			{
				ret = 2;
				
			}else
			{
				ret = 1;	
			}
			break;
		}	
	}	
		
	return ret; 
}

//换向定位
unsigned char Before_Run_location(void)
{
	if(fabs(g_can_data.Zrun)>30) //定位行走超过20mm,异常
	{
		Motor_RunZ_stop();	
		Err_Dingweiovertm = 1;
        LOG_ERROR("行走前定位检查定位板，超检测距离，给定检测距离30mm,实际行走%f",g_can_data.Zrun);
		motor_run.run_begin = order_stop;
		return 1;
	}
	
	if(++motor_run.RunGoZeroTm>200) //10s
	{
		motor_run.RunGoZeroTm = 0;
		Motor_RunZ_stop();	
		Err_Dingweiovertm = 1;
        LOG_ERROR("行走前定位检查定位板超时");
		motor_run.run_begin = order_stop;
		return 1;	
	}

	if(RamData.jack_dir == 2 || RamData.jack_dir == 3) //直行/举起状态
	{
		
		if(((g_IO.StraightPostion1 == postion_touch_on) && (g_IO.StraightPostion2 == postion_touch_on)))
		{
			Motor_RunZ_stop();	
			CANsend.flag = 0;
			motor_run.run_zero_t = 0;
			if(++motor_run.run_endTm>1)  //100ms稳定
			{
				motor_run.run_endTm = 0;
				motor_run.RunGoZeroTm = 0;
				motor_run.run_zero_t = 0;
				return 0;
			}
		}else if((g_IO.StraightPostion1 == postion_touch_on) && (g_IO.StraightPostion2 == postion_touch_off))
		{
			if(motor_run.run_zero_t!=2)
			{
				if(++motor_run.run_zero_times<3)
				{
					Motor_RunZ_stop();
					CANsend.flag = 0;
					return 1;
				}
			}
			motor_run.run_zero_t = 2;
			motor_run.run_zero_times = 0;
			CANsend.flag = 0;
			motor_run.run_endTm = 0;
			Motor_RunZ_Low(2);	
				
		
		}else if((g_IO.StraightPostion1 == postion_touch_off) && (g_IO.StraightPostion2 == postion_touch_on))
		{
			if(motor_run.run_zero_t!=1)
			{
				if(++motor_run.run_zero_times<3)
				{
					Motor_RunZ_stop();
					CANsend.flag = 0;
					return 1;
				}
			}	
			motor_run.run_zero_t = 1;
			motor_run.run_zero_times = 0;
			CANsend.flag = 0;
			motor_run.run_endTm = 0;
			Motor_RunZ_Low(1);					
		}
        else if(FlashInfo.close_hole_location != 1) // !=1 启用孔定位
        {  
            if((g_IO.Hole_math_X == 0) && (g_IO.Hole_math_Y == 0)) //孔定位
            {			
                Motor_RunZ_stop();	
                CANsend.flag = 0;
                motor_run.run_zero_t = 0;
                if(++motor_run.run_endTm>1)  //100ms稳定
                {
                    motor_run.run_endTm = 0;
                    motor_run.RunGoZeroTm = 0;
                    motor_run.run_zero_t = 0;
                    return 0;
                }
            }else if((g_IO.Hole_math_X == 0) && (g_IO.Hole_math_Y == 1))
            {
                if(motor_run.run_zero_t!=2)
                {
                    if(++motor_run.run_zero_times<3)
                    {
                        Motor_RunZ_stop();
                        CANsend.flag = 0;
                        return 1;
                    }
                }
                motor_run.run_zero_times = 0;
                motor_run.run_zero_t = 2;
                CANsend.flag = 0;
                Motor_RunZ_Low(2);		
            }else if((g_IO.Hole_math_X == 1) && (g_IO.Hole_math_Y == 0))
            {
                if(motor_run.run_zero_t!=1)
                {
                    if(++motor_run.run_zero_times<3)
                    {
                        Motor_RunZ_stop();
                        CANsend.flag = 0;
                        return 1;
                    }
                }
                motor_run.run_zero_times = 0;
                motor_run.run_zero_t = 1;
                CANsend.flag = 0;
                Motor_RunZ_Low(1);			
            }
        }       
        else
		{
			if(motor_run.run_zero_t == 1)
			{
				Motor_RunZ_Low(1);	
			}else
			{
				Motor_RunZ_Low(2);	
			}		
		}
	}else if(RamData.jack_dir == 1) //横行状态
	{
		if(((g_IO.CrossLeft == postion_touch_on) && (g_IO.CrossRight == postion_touch_on)))
		{
			Motor_RunZ_stop();	
			CANsend.flag = 0;
			if(++motor_run.run_endTm>1)  //100ms稳定
			{
				motor_run.run_endTm = 0;
				motor_run.RunGoZeroTm = 0;
				motor_run.run_zero_t = 0;
				return 0;
			}
		}else if((g_IO.CrossLeft == postion_touch_on) && (g_IO.CrossRight == postion_touch_off))
		{
			if(motor_run.run_zero_t!=2)
			{
				if(++motor_run.run_zero_times<2)
				{
					Motor_RunH_stop();
					CANsend.flag = 0;
					return 1;
				}
			}
			motor_run.run_zero_t = 2;
			motor_run.run_zero_times = 0;
			CANsend.flag = 0;
			motor_run.run_endTm = 0;
			Motor_RunH_Low(2);						
		
		}else if((g_IO.CrossLeft == postion_touch_off) && (g_IO.CrossRight == postion_touch_on))
		{
			if(motor_run.run_zero_t!=1)
			{
				if(++motor_run.run_zero_times<2)
				{
					Motor_RunH_stop();
					CANsend.flag = 0;
					return 1;
				}
			}	
			motor_run.run_zero_t = 1;
			motor_run.run_zero_times = 0;
			CANsend.flag = 0;
			motor_run.run_endTm = 0;
			Motor_RunH_Low(1);					
		}else
		{	
			if(motor_run.run_zero_t == 1)
			{
				Motor_RunH_Low(1);	
			}else
			{
				Motor_RunH_Low(2);	
			}	
		}
	}
	return 1;
}

//起点校验
static unsigned char check_start_id()
{

    if(FlashInfo.factorytest_mode==1 || RamData.encode_adjust_flag==1 || RamData.encode_adjust_flagH==1 || motor_run.start_id_check==1)
    {
        return 0;
    }

    //起点校验：收到任务时给扫码清零，行走前读到码值后与起点坐标校验
    if((g_scan_data.x != 0) || (g_scan_data.y != 0) || (g_scan_data.z != 0) )
    {
        if(g_scan_data.property == 3) //提升机校验x y
        {
            // if(0!=StrCmp((u8*)&RamData.TP_start_id[0],&RamData.TP_sacn_point[1],2)) //起点坐标和扫码值不同
			if((g_scan_data.x != RamData.TP_start_id[0]) || (g_scan_data.y != RamData.TP_start_id[1]) )
            {
                Err_scan  = 1;
                RamData.z_run_s_commd = 0;
                RamData.h_run_s_commd = 0;
				motor_run.run_begin = order_stop;
                WCS_Ack(1);	
                return 1;                             
            }
        }else                               //正常板 校验XYZ
        {
            // if(0!=StrCmp((u8*)&RamData.TP_start_id[0],&RamData.TP_sacn_point[1],3)) //起点坐标和扫码值不同
			if(g_scan_data.x != RamData.TP_start_id[0] || g_scan_data.y != RamData.TP_start_id[1] || g_scan_data.z != RamData.TP_start_id[2])
            {
                Err_scan  = 1;
                RamData.z_run_s_commd = 0;
                RamData.h_run_s_commd = 0;
				motor_run.run_begin = order_stop;
                WCS_Ack(1);	
                return 1;            
            } 
        }                    
    }
    motor_run.start_id_check = 1;
    return 0;         
}



// 后避障命令失败时停止当前纵向任务并置雷达通信错误，避免无限重试或绕过避障。
// 本函数只处理本次任务的安全停止，错误位由网页复位流程统一清除（对齐 shuttle-本地任务-vis）。
static void StopZTaskForRadarFailure(const char* reason)
{
	(void)reason;

	pthread_mutex_lock(&RamData_mutex);
	Err_radar_comm_timeout = 1;
	RamData.err_total = 1;
	RamData.taskResult = 0x03;
	pthread_mutex_unlock(&RamData_mutex);
	motor_run.run_begin = order_stop;
	Motor_RunZ_stop();
	LOG_ERROR("[motor_run] %s，纵向任务已停止", reason);
}

// 右避障命令失败时停止当前横向任务并置雷达通信错误，避免无避障盲跑。
static void StopHTaskForRadarFailure(const char* reason)
{
	(void)reason;

	pthread_mutex_lock(&RamData_mutex);
	Err_radar_comm_timeout = 1;
	RamData.err_total = 1;
	RamData.taskResult = 0x03;
	pthread_mutex_unlock(&RamData_mutex);
	motor_run.run_begin = order_stop;
	Motor_RunH_stop();
	LOG_ERROR("[motor_run] %s，横向任务已停止", reason);
}

void Run_AllMotor(void)
{
	static unsigned char right_radar_checked = 0;
	unsigned char ElevatorRet = 0;
	int camera_index = 0;
	float h_run_s_commd = 0;
	float z_run_s_commd = 0;

	if (LocalExecution_TakeAbort())
	{
		int horizontal;
		pthread_mutex_lock(&RamData_mutex);
		horizontal = (RamData.move_dir == Run_H_L || RamData.move_dir == Run_H_R);
		pthread_mutex_unlock(&RamData_mutex);
		LocalMotor_FailLoadedMove(horizontal);
		return;
	}

	pthread_mutex_lock(&RamData_mutex);	
	motor_run.run_begin = RamData.run_begin;
	motor_run.z_run_s_commd = RamData.z_run_s_commd;
	motor_run.h_run_s_commd = RamData.h_run_s_commd;
	pthread_mutex_unlock(&RamData_mutex);
    if (motor_run.run_begin != order_stop) RssiCancelSample();
	if (motor_run.run_begin != order_run_Cross_check1) right_radar_checked = 0;

    switch(motor_run.run_begin)
    {
		
		case order_run_front_check1://直行前检查顶升状态
		{
			motor_run.finish_check_sensor = 0;
			motor_run.jack_delay = 0;
			motor_run.start_id_check = 0;
			motor_run.location_scan_tim = 0;


 			motor_run.run_zero_t = 0; //定位时速度模式行走方向清零 			
            motor_run.take_over_time = 0;
			motor_run.RunGoZeroTm = 0;
			RamData.loc_reverse_flag = 0;
			scan.encode_check_state = 0;
			// 新纵向任务起步前清除上一轮避障状态残留，避免无障碍时误等 5 秒
			avoid_obstacle.flag = 0;
			avoid_obstacle.first_run_flag = 0;
 
			if(RamData.z_run_s_commd>=0){ //雷达方向-前
	#if CHANGE_FRONT_BACK_DIR  
				avoid_obstacle.dir = TF_back;
				Run.run_dir_order = 2;                         
	#else
				avoid_obstacle.dir = TF_front;
				// Run.run_dir_order = 1;                 
				
	#endif         	
				// 当前测试车仅安装后向(ov_v_1=14982)与右向(ov_v_3=14984)双相机，前向无避障相机；
				// 			 * 后续切回四相机现场车时恢复前避障区域切换：
				// 			if(FlashInfo.ZCollision_mode == 1)
				// 			{
				// 				camera_index = Get_Zone_Index(UDP_PORT_FRONT);
				// 				LOG_DEBUG("避障索引: %d\n", camera_index);
				// 				if((FlashInfo.flex_s_omore == 0 && RamData.hasrack!=1) ||
				// 				   (FlashInfo.flex_s_omore == 1 && (g_IO.Back_thing != postion_touch_on && g_IO.Front_thing != postion_touch_on)))
				// 				{
				// 					if(camera_index != 1)
				// 					{
				// 						Pause_Udp_Request();
				// 						usleep(100000);
				// 						Switch_To_Zone1(UDP_PORT_FRONT);
				// 						usleep(100000);
				// 						Resume_Udp_Request();
				// 						break;
				// 					}
				// 				}else
				// 				{
				// 					if(camera_index != 2)
				// 					{
				// 						Pause_Udp_Request();
				// 						usleep(100000);
				// 						Switch_To_Zone2(UDP_PORT_FRONT);
				// 						usleep(100000);
				// 						Resume_Udp_Request();
				// 						break;
				// 					}
				// 				}
				// 			}
			}else{ 					//雷达方向-后
				
	#if CHANGE_FRONT_BACK_DIR  
				avoid_obstacle.dir = TF_front;
				Run.run_dir_order = 1;                         
	#else
				avoid_obstacle.dir = TF_back;
				// Run.run_dir_order = 2;                 
				
	#endif     

				if(FlashInfo.ZCollision_mode == 1)
				{
					camera_index = Get_Zone_Index(UDP_PORT_BACK);//获取后避障索引
					LOG_DEBUG("避障索引: %d\n", camera_index);
					if(camera_index < 0)
					{
						// 后避障服务不可用时禁止进入纵向行走，避免无限重试或绕过避障
						StopZTaskForRadarFailure("后避障服务无响应(port=14982)");
						break;
					}
					if((FlashInfo.flex_s_omore == 0 && RamData.hasrack!=1) ||\
					(FlashInfo.flex_s_omore == 1 && (g_IO.Back_thing != postion_touch_on&&g_IO.Front_thing != postion_touch_on))   
					)              				
					{
						if(camera_index != 1)
						{
							int switch_result;
							Pause_Udp_Request();
							usleep(100000);
							switch_result = Switch_To_Zone1(UDP_PORT_BACK);
							usleep(100000);
							Resume_Udp_Request();
							if(switch_result != 0)
							{
								StopZTaskForRadarFailure("后避障区域切换失败(zone=1)");
							}
							break;
						}
					}else //有货，索引用2
					{
						if(camera_index != 2)
						{
							int switch_result;
							Pause_Udp_Request();
							usleep(100000);
							switch_result = Switch_To_Zone2(UDP_PORT_BACK);
							usleep(100000);
							Resume_Udp_Request();
							if(switch_result != 0)
							{
								StopZTaskForRadarFailure("后避障区域切换失败(zone=2)");
							}
							break;
						}
					}
				}

			}					            
            
            
            
			if(FlashInfo.flex_s_omore == 0) //调试工具-回拉距离   0-系统
			{
				if(RamData.hasrack == 0) //车上无货物，配合rcs
				{
					if(1 == motor_jacking_front(0))//不是直行状态，需要顶升切换
					{                     
						motor_clear_count(ZrunID);	
						if(FlashInfo.flex_Up_DD == 1) //提升机取货距离  提升机检测
						{
							if(RamData.TP_start_id[2]!=1) //1层不检测提升机
							{
								motor_run.run_begin = order_elevator_check;
							}else
							{
								motor_run.run_begin = order_run_front_check2;
							}
							
							
						}else
						{					
							motor_run.run_begin = order_run_front_check2;
							
						}										
					
					}
				}else{							//托盘车上有货
                    
					if(1 == motor_jacking_put())//不是顶起状态，需要顶升切换
					{
						motor_clear_count(ZrunID);					
						if(FlashInfo.flex_Up_DD == 1) //提升机取货距离  提升机检测
						{
							if(RamData.TP_start_id[2]!=1) //1层不检测提升机
							{
								motor_run.run_begin = order_elevator_check;
							}else
							{
								motor_run.run_begin = order_run_front_check2;
							}
							
						}else
						{					
							motor_run.run_begin = order_run_front_check2;
							
						}
					}					
				}
			}else{ //java脚本
				if(1 == motor_jacking_front(1))//不是直行状态，需要顶升切换
				{
					motor_clear_count(ZrunID);
					motor_run.run_begin = order_run_front_check2;					 
				}			
			}			
			break;
		}
		
		case order_elevator_check: //换向完成检查提升机
		{	
			ElevatorRet = ElevatorDetection(RamData.z_run_s_commd);
			if(1 == ElevatorRet) //将向前进提升机
			{ 
				if(g_IO.ElevatorFront != 1)
				// if(0)
				{
					Err_NoElevator=1; //未检测到提升机报警
					RamData.z_run_s_commd = 0;
					motor_run.run_begin = order_stop;	
					Alarm_state = 1;
					WCS_Ack(1);	
					Motor_RunZ_stop(); 
					break;
				}else{ //100ms防抖
					if(++motor_run.ElevatorDelay<2)
					{ 
						break;
					}
					motor_run.ElevatorDelay=0;
					motor_run.run_begin = order_run_front_check2;
				}
			}else if(2 == ElevatorRet) //将向后进提升机
			{ 
				if(g_IO.ElevatorBack != 1)
				//if(0)
				{
					Err_NoElevator=1; //未检测到提升机报警
					RamData.z_run_s_commd = 0;
					motor_run.run_begin = order_stop;	
					Alarm_state = 1;
					WCS_Ack(1);	
					Motor_RunZ_stop();  
					break;
				}else{ //100ms防抖
					if(++motor_run.ElevatorDelay<2)
					{ 
						break;
					}
					motor_run.ElevatorDelay=0;
					motor_run.run_begin = order_run_front_check2;
				}
			}else //不进提升机
			{
				motor_run.run_begin = order_run_front_check2;
			}
			break;
		}
	
		case order_run_front_check2://检查定位状态
		{	           
            //找定位板
            if(motor_run.finish_check_sensor == 0)
            {
                if(Before_Run_location() == 0) motor_run.finish_check_sensor = 1;
                break;   
            }

			//检查编码器清零
			if(++motor_run.jack_delay >= 2) //防止车晃动光电检测异常3*50=150ms
			{                                    
				motor_run.jack_delay = 0;
				if(fabs(g_can_data.Zrun)>10) //编码器未清零
				{ 
					motor_clear_count(ZrunID);
					break;
				}else{
					if(fabs(RamData.z_run_s_commd)<10 )
					{
						motor_run.run_begin = order_stop;
						break;
					}
					Motor_RunZ_location(1);
				}
			}		
			break;
		}
		case order_run_front://开始行走动作
		{
            if(FlashInfo.TCP_UDP_type == 2 || RamData.task_source == SHUTTLE_TASK_SOURCE_SELF) //连PES或本地任务均进行起点扫码校验
            {
    			//起点校验
                if(check_start_id() == 1 )  
                {
                    break;
                }
            }
                                 
 			if(FlashInfo.ZCollision_mode == 1)
 			{ 
				// 当前测试车仅后向(z_run_s_commd < 0)安装避障相机；切回四相机环境时去掉方向限制
				if(RamData.z_run_s_commd < 0)
				{
					unsigned char obs_ret = avoid_obstacle_run();
					if(obs_ret == 0)
					{
						avoid_obstacle.Zrun_temp_old = RamData.Zrun_s_commd_record;
//						if(avoid_obstacle.obstacle_state != 0) 
							CANsend.flag = 0;
						motor_run_Z();
						avoid_obstacle.first_run_flag = 1;
					}
					else if(obs_ret == 3 || Err_obstacle_Z == 1 || Err_obstacle_H == 1 || RamData.run_begin == order_stop)
					{
						// 避障报警或雷达故障停车后同步置停止态，避免末尾被 motor_run.run_begin 覆盖回运行态
						motor_run.run_begin = order_stop;
					}
				}else
				{
					motor_run_Z();
				}
                
 			}else
			{
				motor_run_Z();
			}		
			if(RamData.debugbuf[0] == 9)
			{
				motor_run.RunGoZeroTm = 0;
				motor_run.run_begin = order_run_front_zero;
				RamData.debugbuf[0] = 10;
			}
			break;
		}
		case order_run_front_zero://直行找点
		{
			RamData.taskResult = 1;
			Motor_RunZ_location(0);
			break;
		}
		case order_jack://举升动作
		{
			 //举起
			RamData.taskResult = 1;
			jack_task();
			break;
		}
		case order_no1://无
			break;
		case order_run_Cross_check1://横行前检查顶升状态
		{
            
            motor_run.finish_check_sensor = 0;
			motor_run.jack_delay = 0;
			motor_run.start_id_check = 0;
			motor_run.location_scan_tim = 0;


 			motor_run.run_zero_t = 0; //定位时速度模式行走方向清零 			
            motor_run.take_over_time = 0;
			motor_run.RunGoZeroTm = 0;
			RamData.loc_reverse_flag = 0;
			scan.encode_check_state = 0;
			// 新横向任务起步前清除上一轮避障状态残留，避免无障碍时误等 5 秒
			avoid_obstacle.flag = 0;
			avoid_obstacle.first_run_flag = 0;
            
			if(RamData.h_run_s_commd>0){ //雷达方向-右
				avoid_obstacle.dir = TF_right_F;
				// RunH.run_dir_order = 2;
			}else{ 					//雷达方向-左
				avoid_obstacle.dir = TF_left_F;
				// RunH.run_dir_order = 1;
			}

			// 向右横行且启用避障时，发车前探活一次右避障服务(port=14984)，无响应直接拒发车
			if (RamData.h_run_s_commd > 0 && FlashInfo.HCollision_mode == 1 && !right_radar_checked)
			{
				camera_index = Get_Zone_Index(UDP_PORT_RIGHT);
				LOG_DEBUG("右避障索引: %d\n", camera_index);
				if (camera_index < 0)
				{
					StopHTaskForRadarFailure("右避障服务无响应(port=14984)");
					break;
				}
				right_radar_checked = 1;
			}

			if(1 == motor_jacking_cross())//不是横行状态，需要顶升切换
			{
				if(!LocalMotor_CheckCrossLoad()) break;
				
	            motor_clear_count(ZrunID); // 清除行走编码器的值				                   
                motor_run.run_begin = order_run_Cross_check2;              
			}
			break;
		}
		case order_run_Cross_check2://检查定位状态				
		{	           
            //找定位板
            if(motor_run.finish_check_sensor == 0)
            {
                if(Before_Run_location() == 0) 
				{
					motor_run.finish_check_sensor = 1;
				}else
				{
					break;
				}
            }
            
            
			if(++motor_run.jack_delay >= 3) //防止车晃动光电检测异常30*50=1500ms
			{
				motor_run.jack_delay = 0;
				if(fabs(g_can_data.Hrun)>10){ //编码器未清零
					motor_clear_count(ZrunID);
					break;
					
				}else{
					if(RamData.h_run_s_commd == 0)
					{
						motor_run.run_begin = order_stop;
						break;
					}
					Motor_RunH_location(1);
				}
			}

			break;
		}
		case order_run_Cross://开始横行
		{
            if(FlashInfo.TCP_UDP_type == 2 || RamData.task_source == SHUTTLE_TASK_SOURCE_SELF) //连PES或本地任务均进行起点扫码校验
            {
                if(check_start_id() == 1 )  
                {
                    return;
                }
            }
			RamData.taskResult = 1;

			// 当前测试车仅右向(h_run_s_commd > 0)安装避障相机；切回四相机环境时去掉方向限制
			if(RamData.h_run_s_commd > 0)
			{
				if(FlashInfo.HCollision_mode == 1) //开避障
				{       
					unsigned char obs_ret = avoid_obstacle_run();
					if(obs_ret == 0)
					{
						avoid_obstacle.Zrun_temp_old = RamData.Hrun_s_commd_record;
//						if(avoid_obstacle.obstacle_state != 0) 
							CANsend.flag = 0;
						motor_run_H();
						avoid_obstacle.first_run_flag = 1;
					}
					else if(obs_ret == 3 || Err_obstacle_Z == 1 || Err_obstacle_H == 1 || RamData.run_begin == order_stop)
					{
						// 避障报警或雷达故障停车后同步置停止态，避免末尾被 motor_run.run_begin 覆盖回运行态
						motor_run.run_begin = order_stop;
					}
				}else                              //不开避障
				{
					motor_run_H();
				}
			}else
			{
				motor_run_H();
			}
            
			
			if(RamData.debugbuf[0] == 9)
			{
				motor_run.RunGoZeroTm = 0;
				motor_run.run_begin = order_run_Cross_zero;
				RamData.debugbuf[0] = 10;
			}
			break;
		}
		case order_run_Cross_zero://横行定位
		{
			RamData.taskResult = 1;
			Motor_RunH_location(0);
			break;
		}
    }
//    LOG_DEBUG("motor_run.run_begin=%d\n",motor_run.run_begin);

	pthread_mutex_lock(&RamData_mutex);	
	RamData.run_begin = motor_run.run_begin;
	pthread_mutex_unlock(&RamData_mutex);
}