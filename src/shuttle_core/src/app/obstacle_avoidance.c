
#include "math.h"
#include "../app/obstacle_avoidance.h"
#include "../driver/can/can_motor.h"
#include "wcs.h"
#include "../common/log.h"

void FreeNow(void);
void FreeNow1(void);
avoid_obstacle_t avoid_obstacle;




// void change_radar_dir(void)
// {
// //----------------获取雷达信息
//     if(RamData.run_begin == order_run_front || RamData.run_begin == order_run_front_check1 || RamData.run_begin == order_run_front_check2)//直行动作北醒
//     {
//         if(Run.run_dir_order == 1)//向前
//         {
//             avoidObstacl_read_data (TF_front);
//         }
//         else
//         {   //向后
//             avoidObstacl_read_data (TF_back);
            
//         }
//     }
//     else if(RamData.run_begin == order_run_Cross_check1 || RamData.run_begin == order_run_Cross_check2 || RamData.run_begin == order_run_Cross || RamData.run_begin == order_run_Cross_zero )//横行动作-宜科
//     {
//         if(RunH.run_dir_order == 1)//向左
//         {
//             avoidObstacl_read_data (TF_left_F);
//         }
//         else
//         {   //向右
//             avoidObstacl_read_data (TF_right_F);
//         }

//     }
// }


/**
*@brief避障变址变速
*@param run_s_commd 运动距离值
*@param CANRun 编码器值
*@param ChangeDistance 想要变速至的距离
*@return 
*/
unsigned char Anti_Run(float run_s_commd,float CANRun,float ChangeDistance)
{
	static float Zrun_temp = 0;
    static unsigned short Dist_temp = 0;
    static unsigned short Bz_delay2=0;
    static unsigned short Bz_delay3=0;
    static unsigned short Bz_delay4=0;
    static unsigned short Bz_delay5=0;
    static unsigned short Bz_delay6=0;
	
//	if((fabs(run_s_commd) - fabs(CANRun)) > (avoid_obstacle.dist_mm-5))  //剩余距离大于雷达距离，需要防撞，目标位移唯一调整为障碍物跟前
	if((fabs(run_s_commd) - fabs(CANRun)) > (avoid_obstacle.dist_mm+50)) 
    {		
		Dist_temp= avoid_obstacle.dist_mm;
		if(Dist_temp>4000)
		{	
			Dist_temp=4000;
			Bz_delay4 = 0;
            Bz_delay3 = 0;
            Bz_delay6=0;
		}else
        {
            Bz_delay5=0;
        }

		//第一次启动，检查前方货位
		if(avoid_obstacle.first_run_flag==0)
		{
			//载货时检测
			if((FlashInfo.flex_s_omore == 0 && RamData.hasrack==1) ||\
               (FlashInfo.flex_s_omore == 1 && (RamData.jack_dir == 3))   
			)
			{
				if(Dist_temp<1000) //一米内有障碍物
				{
					LOG_INFO("Err_obstacle_Z:avoid_obstacle.first_run_flag=%d  avoid_obstacle.dist_mm=%d",avoid_obstacle.first_run_flag,Dist_temp);
					if(RamData.run_begin == order_run_front)
					{					
						Err_obstacle_Z=1;
					}
					else
					{
						Err_obstacle_H=1;
					}
					
					Alarm_state = 1;
					RamData.run_begin = order_stop;
					WCS_Ack(1);			
					motor_stop(2,ZrunID); 
				}else
				{
					// avoid_obstacle.first_run_flag=1;
				}
			}

		}


//小于35cm报警		
		if(Dist_temp<=450 &&  Dist_temp>=400)
		{
            Bz_delay3 = 0;
            Bz_delay6=0;
            avoid_obstacle.contine_run_time = 0;
		
			// if(avoid_obstacle.first_run_flag==0)
			// {							
			// 	LOG_INFO("Err_obstacle_Z:avoid_obstacle.first_run_flag=%d  avoid_obstacle.dist_mm=%d",avoid_obstacle.first_run_flag,Dist_temp);
			// 	if(RamData.run_begin == order_run_front)
			// 	{					
			// 		Err_obstacle_Z=1;
			// 	}
			// 	else
			// 	{
			// 		Err_obstacle_H=1;
			// 	}
				
			// 	Alarm_state = 1;
			// 	RamData.run_begin = order_stop;
			// 	WCS_Ack(1);			
			// 	motor_stop(2,ZrunID); 
			// }

			if(++Bz_delay2>20)//1s
			{
				Bz_delay2=0;							
				motor_stop(2,ZrunID);
				
				if(RamData.run_begin == order_run_front)
				{
					Err_obstacle_Z=1;
					LOG_ERROR("Err_obstacle_Z=1,avoid_obstacle.dist_mm=%d",Dist_temp);
				}
				else
				{
					Err_obstacle_H=1;
					LOG_ERROR("Err_obstacle_H=1,avoid_obstacle.dist_mm=%d",Dist_temp);
				}
				
				Alarm_state = 1;
				RamData.run_begin = order_stop;
				WCS_Ack(1);
				
	
				return 1;
			} 			
		}
//距离大于60cm
		if(Dist_temp >= 800 && Dist_temp<4000)
		{
			Bz_delay2 = 0; //35计时清零
//			Bz_delay4 = 0;
			Bz_delay6 = 0;
			if(run_s_commd>=0) 
			{								
//				Zrun_temp= (ChangeDistance)+(avoid_obstacle.dist_mm-500);  //避撞距离 	障碍物前30cm	450	
                Zrun_temp= (ChangeDistance)+(Dist_temp-650);  //避撞距离 	障碍物前30cm	450	
			}
			else if(run_s_commd<0)
			{								
//				Zrun_temp= (ChangeDistance)-(avoid_obstacle.dist_mm-500);  //避撞距离 	
                Zrun_temp= (ChangeDistance)-(Dist_temp-650);  //避撞距离 							
			}
            if(RamData.run_begin == order_run_front)        //直行
            {
                if(fabs(Zrun_temp) > (fabs(RamData.Zrun_s_commd_record) + 300))  return 0; //计算避障位移大于上位命令+1米，舍弃
                
			}else if(RamData.run_begin == order_run_Cross)  //横行
            {
                if(fabs(Zrun_temp) > (fabs(RamData.Hrun_s_commd_record) + 300))  return 0; //计算避障位移大于上位命令+1米，舍弃
            }
			if(fabs(avoid_obstacle.Zrun_temp_old - Zrun_temp) > 100) //变速距离大于30mm才变速,避免雷达跳动值
			{
                
				if(++Bz_delay3>5) //250ms后
				{
                    if(RamData.run_begin == order_run_front)        //直行   
                    {
                        if(fabs(Zrun_temp) < (fabs(g_can_data.Zrun) + 50))
                        {
							LOG_ERROR("Zrun_temp<g_can_data.Zrun,Zrun_temp=%f  g_can_data.Zrun=%f\n",Zrun_temp,g_can_data.Zrun);

                            if(Zrun_temp > 0)
							{
								Zrun_temp = g_can_data.Zrun+50;
							}else
							{
								Zrun_temp = g_can_data.Zrun-50;
							}
                        }
                    }else if(RamData.run_begin == order_run_Cross)  //横行
                    {
                        if(fabs(Zrun_temp) < (fabs(g_can_data.Hrun) + 50))
                        {
                            if(Zrun_temp > 0)
							{
								Zrun_temp = g_can_data.Hrun+50;
							}else
							{
								Zrun_temp = g_can_data.Hrun-50;
							}
                            
                        }                
                    }                    
                    
                    // if( ( fabs(Zrun_temp)-fabs(avoid_obstacle.Zrun_temp_old) ) >100 ) //避障值变大，5s后再动
                    // {
                    //     if(++avoid_obstacle.contine_run_time<50)
                    //     {
                    //         LOG_DEBUG("wait 5s \n");
                    //         return 1;
                    //     }
                        
                    // }
                    avoid_obstacle.contine_run_time = 0;
					Bz_delay3 = 0;
					Bz_delay4 = 0;
					avoid_obstacle.Zrun_temp_old = Zrun_temp;
                    LOG_INFO("避障距离-Zrun_temp=%f  avoid_obstacle.dist_mm=%d CANRun=%f!!!\n",avoid_obstacle.Zrun_temp_old,avoid_obstacle.dist_mm,CANRun);
					CANsend.flag=0;
					LS_ModeTwo(FlashInfo.run_a1,FlashInfo.run_a2,FlashInfo.run_Vmax,Zrun_temp, ZrunID);
					avoid_obstacle.flag = 1; 
                    return 1;
				}							
			}else{ //避障中
				FreeNow();
				if(++Bz_delay4>3000) //50ms*20=1s  20=1s   3min = 180s 180*20=3600 //超过3分钟报警
				{
					// LOG_INFO("Err_obstacle_Z: same distance\n");
					Bz_delay4 = 0;
					if(RamData.run_begin == order_run_front)
					{
						Err_obstacle_Z=1;
						LOG_INFO("Err_obstacle_Z: same distance for 1min\n");
					}
					else
					{
						Err_obstacle_H=1;
						LOG_INFO("Err_obstacle_H: same distance for 1min\n");
					}
					motor_stop(2,ZrunID);	
					RamData.runtestflag = 1;
					Alarm_state = 1;
					RamData.run_begin = order_stop;
					WCS_Ack(1);
				}               
				
			}

		}else if(Dist_temp>350 && Dist_temp<700) //350-600mm间
		{
            Bz_delay3=0;
			Bz_delay2 = 0;
			if(++Bz_delay4>1200) //120*50*50=6000ms=6*50s=300s //超过5分钟报警
			{
				Bz_delay4 = 0;
				if(RamData.run_begin == order_run_front)
				{
					Err_obstacle_Z=1;
				}
				else
				{
					Err_obstacle_H=1;
				}			
				Alarm_state = 1;
				RamData.run_begin = order_stop;
				WCS_Ack(1);
			}
            if(++Bz_delay6 > 40) //2s
            {
                motor_stop(2,ZrunID);
            }
			RamData.runtestflag = 2;			
		}	
		return 1;
	}else //路径上无障碍物
	{
		if(avoid_obstacle.flag) //进入过避障
		{
		  if(++Bz_delay5>100)//5s
		  {
			Bz_delay5=0;
			Bz_delay2= 0;
			Bz_delay3= 0;
			Bz_delay4 = 0;
			avoid_obstacle.flag = 0;
            avoid_obstacle.contine_run_time = 0;
			return 0;
		  }
		  else
		  {
			return 1;            
		  }
		}else
		{
			return 0;
		}
	}

}

//#define DEBUG_Print

 unsigned char avoid_obstacle_run(void)
{

    static unsigned short Bz_delay1=0;
    static unsigned char retVal = 1;
	
    if(RamData.err_total)  //有报警
    {
        motor_stop(2,ZrunID);	
#ifdef DEBUG_Print   
        LOG_DEBUG("avoid_obstacle_run-err_total\n");
#endif     
        return 3;    
    }

	if(g_distance_data.valid == 0 || g_distance_data.io_result == 0) 
	{
		g_distance_data.min_distance = 0xFFFF;
	}
	
    avoid_obstacle.dist_mm = g_distance_data.min_distance;
    avoid_obstacle.obstacle_state = 1;
#ifdef DEBUG_Print   
        LOG_DEBUG("avoid_obstacle.dist_mm=%d\n",avoid_obstacle.dist_mm);
#endif  

    if((avoid_obstacle.obstacle_state == 0) || (avoid_obstacle.first_run_flag == 0 && avoid_obstacle.dist_mm >1000)) //避障结束或第一次行走是直接返回
    {
        return 0;
    }  
    if((RamData.run_begin == order_run_front) && (fabs(g_can_data.Zrun) > fabs(RamData.z_run_s_commd) - 800) )
	{
		return 0;
	}
	if((RamData.run_begin == order_run_Cross) && (fabs(g_can_data.Hrun ) > fabs(RamData.h_run_s_commd) - 800) )
	{
		return 0;
	}
        
	/* 雷达盲区，7000至150之间不作判断直接跑 */
    if(avoid_obstacle.dist_mm >= 4200) 	
    {
        avoid_obstacle.contine_run_time = 0;
        if(RamData.run_begin == order_run_front)  
        {
            avoid_obstacle.Zrun_temp_old = RamData.Zrun_s_commd_record;
        }else
        {
            avoid_obstacle.Zrun_temp_old = RamData.Hrun_s_commd_record;
        }        
		if(avoid_obstacle.flag) //进入过避障
		{
			if(++Bz_delay1>100)//5s  进入避障后
			{
				return 0;
			}    
			else
			{
				return 1;
			}
		}else
		{
			return 0;
		}
    }else{
        Bz_delay1=0;
    }
  

  //-------------------------------------防撞--------------------------------------------------//	
  
 	
	switch(RamData.run_begin) 
	{	
		case order_run_front://直行
		{
			if(avoid_obstacle.obstacle_state == 1)
			{
				if((FlashInfo.flex_s_omore == 0 && RamData.hasrack==1) ||\
				   (FlashInfo.flex_s_omore == 1 && (g_IO.Front_thing || g_IO.Back_thing))
				)
				{			
					
					retVal = Anti_Run(RamData.z_run_s_commd,g_can_data.Zrun*FlashInfo.runZ_s0,g_can_data.Zrun/FlashInfo.runZ_s0);
					
				}else{
					if(RamData.z_run_s_commd > 0)
					{
						retVal = Anti_Run(RamData.z_run_s_commd - 5,g_can_data.Zrun,g_can_data.Zrun/FlashInfo.runZ_s0);
					}else
					{
						retVal = Anti_Run(RamData.z_run_s_commd + 5,g_can_data.Zrun,g_can_data.Zrun/FlashInfo.runZ_s0);
					}
				}
				return retVal;
			}
			break;
		}
		
		case order_run_Cross://横行
		{
			if(avoid_obstacle.obstacle_state == 1)
			{
				if((FlashInfo.flex_s_omore == 0 && RamData.hasrack==1) ||\
				   (FlashInfo.flex_s_omore == 1 && (g_IO.Front_thing || g_IO.Back_thing))
				)				{
					retVal = Anti_Run(RamData.h_run_s_commd,g_can_data.Hrun*FlashInfo.runH_s0,g_can_data.Hrun/FlashInfo.runH_s0);
				}else{
					if(RamData.h_run_s_commd > 0)
					{
						retVal = Anti_Run(RamData.h_run_s_commd-5,g_can_data.Hrun,g_can_data.Hrun/FlashInfo.runH_s0);
					}else{
						retVal = Anti_Run(RamData.h_run_s_commd+5,g_can_data.Hrun,g_can_data.Hrun/FlashInfo.runH_s0);
					}
				}
				return retVal;
			}		 
			break;
		}
		
		case order_run_front_zero:
//			if(avoid_obstacle.dist_mm<10)
//			{
//				
//			}
			break;
		case order_run_Cross_zero:
			
			break;
		
		default:
			break;
	}

	return 1;
	
	
}

void FreeNow(void)
{
  
    // show_data[91] =   (avoid_obstacle.show_cnt++)%10 + 0x30;  
    // show_data[92] =   'o';  
    // show_data[93] =   'n';  
    // show_data[94] =   'e'; 
    // show_data[95] =  avoid_obstacle.dist_mm / 10000 + 0x30;         //雷达距离
    // show_data[96] = (avoid_obstacle.dist_mm % 10000)/1000 + 0x30;   //雷达距离
    // show_data[97] = (avoid_obstacle.dist_mm % 1000)/100+0x30;
    // show_data[98] = (avoid_obstacle.dist_mm % 100) / 10+0x30;
    // show_data[99] = (avoid_obstacle.dist_mm % 10) +0x30;		
}
void FreeNow1(void)
{
 
    // show_data[91] =  (avoid_obstacle.show_cnt++)%10 + 0x30;  
    // show_data[92] =   't';  
    // show_data[93] =   'w';  
    // show_data[94] =   'o'; 
    // show_data[95] =  avoid_obstacle.dist_mm / 10000 + 0x30;  //雷达距离
    // show_data[96] = (avoid_obstacle.dist_mm % 10000)/1000 + 0x30;  //雷达距离
    // show_data[97] = (avoid_obstacle.dist_mm % 1000)/100+0x30;
    // show_data[98] = (avoid_obstacle.dist_mm % 100) / 10+0x30;
    // show_data[99] = (avoid_obstacle.dist_mm % 10) +0x30;	
}