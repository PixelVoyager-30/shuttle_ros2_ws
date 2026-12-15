#include "rcs.h"
#include "../common/typestr.h"
#include "math.h"
#include <stdio.h>
#include <pthread.h>
#include "../driver/can/can_motor.h"
#include "../driver/network/tcp_client.h"
#include "task.h"
#include "../common/log.h"
#include "../common/fleet_state_reporter.h"


static unsigned short CRC16_MB(const unsigned char *data, unsigned int length) {
    unsigned short crc = 0xFFFF;
    unsigned int i, j;

    for (i = 0; i < length; i++) {
        crc ^= data[i];
        for (j = 0; j < 8; j++) {
            if (crc & 0x0001) {
                crc = (crc >> 1) ^ 0xA001;
            } else {
                crc = crc >> 1;
            }
        }
    }
    return crc;
}

static void component_usage(void);





//---------------------------四向托盘穿梭板协议-----------------------------//
//接收数据解析（带任务来源标识：1=PES下发, 2=车端自主）
unsigned char Rcs_shuttle(unsigned char *buf, int len)
{
    return Rcs_shuttle_with_source(buf, len, SHUTTLE_TASK_SOURCE_PES);
}

unsigned char Rcs_shuttle_with_source(unsigned char *buf, int len, unsigned char task_source)
{
    unsigned char run_begin = 0;
    unsigned char run_mode = 0;
    unsigned char taskNo = 0;
    unsigned char pes_taskNo = 0;
    unsigned char err_total = 0;
    unsigned char TP_target_point[3] = {0};
    pthread_mutex_lock(&RamData_mutex);
    run_begin = RamData.run_begin;
    run_mode = RamData.run_mode;
    taskNo = RamData.taskNo;
    pes_taskNo = RamData.pes_taskNo;
    err_total = RamData.err_total;
    TP_target_point[0] = RamData.TP_target_point[0];
	TP_target_point[1] = RamData.TP_target_point[1];
	TP_target_point[2] = RamData.TP_target_point[2];
    pthread_mutex_unlock(&RamData_mutex);
	unsigned long i;
//	unsigned short crc16;
	unsigned int Distance[2];
	HDRecMod *ack_HDRecMod;
	ack_HDRecMod = (HDRecMod*)buf;
	//-----------报文头查找-------------------------//


    for(i = 0; i < (len - 2); i++)
    {
        if((buf[i] == 0xcd) && (buf[i + 1] == 0x20)) //起始帧
        {
           	break;
        }
    }
    if(i == (len - 2))
    {
        return 1;
    }
    CopyRam((unsigned char*)&buf[i], (unsigned char*)buf, len);
	//数据解析
	// crc16 = crc_check((unsigned char *)&buf[4],buf[3]-8);
    
//    LOG_DEBUG("rcs.c-----\n");
	if(ack_HDRecMod->seqNo)//心跳
	{
		LOG_DEBUG("心跳报文");
		return 0;
	}
    
//	 LOG_INFO("收到的报文是：");
//	 int k=0;
//	 for(k = 0; k < len; k++)
//	 {
//	 	LOG_INFO("%02x",buf[k]);
//	 }    
    
	if((task_source == SHUTTLE_TASK_SOURCE_PES && ack_HDRecMod->taskNo == pes_taskNo) ||
       (task_source != SHUTTLE_TASK_SOURCE_PES && ack_HDRecMod->taskNo == taskNo))//指令序号一致，直接丢弃
	{
        pthread_mutex_lock(&RamData_mutex);
        RamData.taskResult = 2;
        if(task_source == SHUTTLE_TASK_SOURCE_PES)
        {
            RamData.pes_taskResult = 2;
        }
		pthread_mutex_unlock(&RamData_mutex);
		LOG_DEBUG("taskNo repeated\n");
		return 1;
	}
	if(run_begin != order_stop)
	{
		LOG_DEBUG("[rcs.c] receive task but RamData.run_begin != order_stop");
		return 1;
	}
//    LOG_INFO("rcs_shuttle 4\n");	
	if((run_mode == 0) || (err_total))
	{
		LOG_DEBUG("[rcs.c] receive task but RamData.run_mode 1= 0 || err_total");
		return 1;
	}
		if(ack_HDRecMod->taskType == Run_Z_F)//后
		{
            Clear_Scan_Data();
            
			//自动状态下才可执行动作
			//点位信息校验
			if(1==StrCmp((unsigned char*)&TP_target_point[0],ack_HDRecMod->start_point,3))
			{
                LOG_INFO("[rcs.c]start point error 8-TP_target_point[0]=%d  RamData.TP_target_point[1]=%d RamData.TP_target_point[2]=%d \n",TP_target_point[0], TP_target_point[1],TP_target_point[2]);
				LOG_INFO("    ack_HDRecMod->start_point[0]=%d  ack_HDRecMod->start_point[1]=%d ack_HDRecMod->start_point[2]=%d\n", ack_HDRecMod->start_point[0], ack_HDRecMod->start_point[1], ack_HDRecMod->start_point[2]);
				return 1;
			}
            pthread_mutex_lock(&RamData_mutex);
			RamData.move_dir =ack_HDRecMod->taskType;
			CopyRam(ack_HDRecMod->start_point,RamData.TP_start_id,3);
			CopyRam(ack_HDRecMod->end_point,RamData.TP_end_id,3);
			RevCopyRam((unsigned char*)&ack_HDRecMod->distance, (unsigned char*)&Distance, 4);//距离
			RamData.z_run_s_commd = -(float)Distance[0];
            RamData.Zrun_s_commd_record = -(float)Distance[0];
			CANsend.flag = 0;
			RamData.task_source = task_source;
			RamData.trajectory_active = 1;
			RamData.run_begin = order_run_front_check1;
            pthread_mutex_unlock(&RamData_mutex);
            // LOG_INFO("RamData.z_run_s_commd=%f\n",RamData.z_run_s_commd);


#if CHANGE_FRONT_BACK_DIR  
                RamData.z_run_s_commd = (float)Distance[0];
//					RamData.z_run_s_commd = (float)Distance[0];
                RamData.Zrun_s_commd_record = (float)Distance[0];            

#endif                   
            
		}
		else if(ack_HDRecMod->taskType == Run_Z_B)//前
		{
            Clear_Scan_Data();

			//自动状态下才可执行动作
			//点位信息校验
			if(1==StrCmp((unsigned char*)&TP_target_point[0],ack_HDRecMod->start_point,3))
			{
                LOG_INFO("[rcs.c]start point error 8-TP_target_point[0]=%d  RamData.TP_target_point[1]=%d RamData.TP_target_point[2]=%d \n",TP_target_point[0], TP_target_point[1],TP_target_point[2]);
				LOG_INFO("    ack_HDRecMod->start_point[0]=%d  ack_HDRecMod->start_point[1]=%d ack_HDRecMod->start_point[2]=%d\n", ack_HDRecMod->start_point[0], ack_HDRecMod->start_point[1], ack_HDRecMod->start_point[2]);
				return 1;
			}
            pthread_mutex_lock(&RamData_mutex);
			RamData.move_dir =ack_HDRecMod->taskType;
			CopyRam(ack_HDRecMod->start_point,RamData.TP_start_id,3);
			CopyRam(ack_HDRecMod->end_point,RamData.TP_end_id,3);
			RevCopyRam((unsigned char*)&ack_HDRecMod->distance, (unsigned char*)&Distance, 4);//距离
			RamData.z_run_s_commd = (float)Distance[0];
            RamData.Zrun_s_commd_record = (float)Distance[0];
			CANsend.flag = 0;
			RamData.task_source = task_source;
			RamData.trajectory_active = 1;
			RamData.run_begin = order_run_front_check1;
            pthread_mutex_unlock(&RamData_mutex);
            // LOG_INFO("RamData.z_run_s_commd=%f\n",RamData.z_run_s_commd);


#if CHANGE_FRONT_BACK_DIR
                RamData.z_run_s_commd = -(float)Distance[0];
//					RamData.z_run_s_commd = (float)Distance[0];
                RamData.Zrun_s_commd_record = -(float)Distance[0];

#endif

		}
		else if(ack_HDRecMod->taskType == Run_H_L)//左
		{
            Clear_Scan_Data();

			//自动状态下才可执行动作
			//点位信息校验
			if(1==StrCmp((unsigned char*)&TP_target_point[0],ack_HDRecMod->start_point,3))
			{
                LOG_INFO("[rcs.c]start point error 8-TP_target_point[0]=%d  RamData.TP_target_point[1]=%d RamData.TP_target_point[2]=%d \n",TP_target_point[0], TP_target_point[1],TP_target_point[2]);
				LOG_INFO("    ack_HDRecMod->start_point[0]=%d  ack_HDRecMod->start_point[1]=%d ack_HDRecMod->start_point[2]=%d\n", ack_HDRecMod->start_point[0], ack_HDRecMod->start_point[1], ack_HDRecMod->start_point[2]);
				return 1;
			}
            pthread_mutex_lock(&RamData_mutex);
			RamData.move_dir =ack_HDRecMod->taskType;
			CopyRam(ack_HDRecMod->start_point,RamData.TP_start_id,3);
			CopyRam(ack_HDRecMod->end_point,RamData.TP_end_id,3);
			RevCopyRam((unsigned char*)&ack_HDRecMod->distance, (unsigned char*)&Distance, 4);//距离
			RamData.h_run_s_commd = (float)Distance[0];
            RamData.Hrun_s_commd_record = (float)Distance[0];
			CANsend.flag = 0;
			RamData.task_source = task_source;
			RamData.trajectory_active = 1;
			RamData.run_begin = order_run_Cross_check1;
			pthread_mutex_unlock(&RamData_mutex);
            // LOG_INFO("RamData.Hrun_s_commd=%f\n",RamData.h_run_s_commd);

		}
		else if(ack_HDRecMod->taskType == Run_H_R)//右
		{
            Clear_Scan_Data();

			//自动状态下才可执行动作
			//点位信息校验
			if(1==StrCmp((unsigned char*)&TP_target_point[0],ack_HDRecMod->start_point,3))
			{
                LOG_INFO("[rcs.c]start point error 8-TP_target_point[0]=%d  RamData.TP_target_point[1]=%d RamData.TP_target_point[2]=%d \n",TP_target_point[0], TP_target_point[1],TP_target_point[2]);
				LOG_INFO("    ack_HDRecMod->start_point[0]=%d  ack_HDRecMod->start_point[1]=%d ack_HDRecMod->start_point[2]=%d\n", ack_HDRecMod->start_point[0], ack_HDRecMod->start_point[1], ack_HDRecMod->start_point[2]);
				return 1;
			}
            pthread_mutex_lock(&RamData_mutex);
			RamData.move_dir =ack_HDRecMod->taskType;
			CopyRam(ack_HDRecMod->start_point,RamData.TP_start_id,3);
			CopyRam(ack_HDRecMod->end_point,RamData.TP_end_id,3);
			RevCopyRam((unsigned char*)&ack_HDRecMod->distance, (unsigned char*)&Distance, 4);//距离
			RamData.h_run_s_commd = -(float)Distance[0];
            RamData.Hrun_s_commd_record = -(float)Distance[0];
			CANsend.flag = 0;
			RamData.task_source = task_source;
			RamData.trajectory_active = 1;
			RamData.run_begin = order_run_Cross_check1;
			pthread_mutex_unlock(&RamData_mutex);
            // LOG_INFO("RamData.Hrun_s_commd=%f\n",RamData.h_run_s_commd);

		}
		else if(ack_HDRecMod->taskType == 5)//顶升托盘
		{
            pthread_mutex_lock(&RamData_mutex);
			RamData.task_source = task_source;
			RamData.trajectory_active = 0;
			RamData.jack_pick_put = 3;
			RamData.run_begin = order_jack;
			pthread_mutex_unlock(&RamData_mutex);
		}
		else if(ack_HDRecMod->taskType == 6)//放下托盘
		{
            pthread_mutex_lock(&RamData_mutex);
			RamData.task_source = task_source;
			RamData.trajectory_active = 0;
			RamData.jack_pick_put = 4;
			RamData.run_begin = order_jack;
			pthread_mutex_unlock(&RamData_mutex);
		}
		else if(ack_HDRecMod->taskType == 7)//设置坐标
		{
            pthread_mutex_lock(&RamData_mutex);
			RssiCancelSample();
            CopyRam(ack_HDRecMod->start_point,RamData.TP_target_point,3);
			RamData.task_source = SHUTTLE_TASK_SOURCE_NONE;
			RamData.trajectory_active = 0;
            pthread_mutex_unlock(&RamData_mutex);

        }
		else if(ack_HDRecMod->taskType == 8)//解除管制--进入手动模式
		{
		}
        pthread_mutex_lock(&RamData_mutex);
		RamData.hasrack = ack_HDRecMod->hasrack;
		RamData.zhuanwanban = ack_HDRecMod->zhuanwanban;
		RamData.HeartAck = 1;//应答
		RamData.taskResult = 1;
        if(ack_HDRecMod->taskType == 7)//设置坐标
        {
            RamData.taskResult = 0;
        }
		RamData.taskNo = ack_HDRecMod->taskNo;//无异常返回时再更新任务号
        if(task_source == SHUTTLE_TASK_SOURCE_PES)
        {
            RamData.pes_taskNo = ack_HDRecMod->taskNo;
            RamData.pes_taskResult = RamData.taskResult;
            RamData.pes_HeartAck = 1;
        }
		pthread_mutex_unlock(&RamData_mutex);
		LOG_INFO("收到任务：任务号=%d 任务类型=%d 任务方向=%d 是否载货=%d 转弯板类型=%d 直行任务距离=%f 横行任务距离%f\n",RamData.taskNo,ack_HDRecMod->taskType,RamData.move_dir,RamData.hasrack,RamData.zhuanwanban,RamData.z_run_s_commd,RamData.h_run_s_commd);
//		LOG_INFO("ack_HDRecMod->hasrack=%d  ack_HDRecMod->zhuanwanban=%d RamData.hasrack=%d RamData.zhuanwanban=%d\n",ack_HDRecMod->hasrack,ack_HDRecMod->zhuanwanban,RamData.hasrack,RamData.zhuanwanban);

        return 0;
}

void RCS_huade_ack(void)
{
	HDCMDACK *ack_rcs_send;
    char run_begin = 0;
    
    pthread_mutex_lock(&RamData_mutex);
    run_begin = RamData.run_begin;
    pthread_mutex_unlock(&RamData_mutex);
    
	ack_rcs_send = (HDCMDACK*)&lwip_send_struct.send_buf;
	ClrRam(lwip_send_struct.send_buf,sizeof(lwip_send_struct.send_buf));
	Get_To_Rcs_Data(ack_rcs_send);
//    LOG_INFO("RCS_____ack_rcs_send.curBarcode[3]=%d\n",ack_rcs_send->curBarcode[3]);
//	//打印ack_rcs_send值-起点坐标、条码值
//	LOG_INFO("ack_rcs_send: start_point[0]=%d start_point[1]=%d start_point[2]=%d\n", ack_rcs_send->start_point[0], ack_rcs_send->start_point[1], ack_rcs_send->start_point[2]);
//	LOG_INFO("ack_rcs_send: barcode[0]=%d barcode[1]=%d barcode[2]=%d barcode[3]=%d\n", ack_rcs_send->curBarcode[0], ack_rcs_send->curBarcode[1], ack_rcs_send->curBarcode[2], ack_rcs_send->curBarcode[3]);

	if(RamData.pes_HeartAck == 0)
	{
		ack_rcs_send->seqNo = RamData.segNo++;	//报文号：报文唯一标识，循环自增，溢出变1；取0时-无任务执行结果返回
		if(RamData.segNo == 0)
		{
			RamData.segNo = 1;
		}
	}else{
		ack_rcs_send->seqNo =0;
		RamData.pes_HeartAck = 0;
	}	
	
	if(run_begin == order_stop)
	{
        RamData.move_dir = 0;
    }
	
	ack_rcs_send->moveDir = RamData.move_dir;						//行驶方向  0:静止中；1~4 对应任务类型的 1~4 四个方向

    
    
	// if(RamData.lowElectricFlag == 1)
	// {
	// 	ack_rcs_send->electric = RamData.power;							//电量   0：表示获取电池电量失败；1-100：表示电量百分比
	// }else
	// {
	// 	ack_rcs_send->electric = (char)(battery.percentage / 10);
	// }

#ifndef RCS    
    RevCopyRam((unsigned char*)&RamData.componentType,(unsigned char*)&ack_rcs_send->componentType,sizeof(ack_rcs_send->componentType));
    component_usage();
    RevCopyRam((unsigned char*)&RamData.usage,(unsigned char*)&ack_rcs_send->usage,sizeof(ack_rcs_send->usage));
#else
	ack_rcs_send->Reserve3[0] = 0;
#endif //RCS    

	ack_rcs_send->crc16 = CRC16_MB(&lwip_send_struct.send_buf,sizeof(HDCMDACK)-4);

	lwip_send_struct.send_len = sizeof(HDCMDACK);

}

/**
******************************
*@brief 	穿梭板部件使用情况
*@param 	
*@return 	
******************************
*/
static void component_usage(void)
{
    switch(RamData.componentType)
    {
        case 1: //直行里程
            RamData.usage = FlashInfo.Mileage;
            RamData.componentType++;
            break;
        case 2: //横行里程
            RamData.usage = FlashInfo.HMileage;
            RamData.componentType++;
            break;
        case 3: //举升次数
            RamData.usage = FlashInfo.runZ_down + FlashInfo.runZ_keep + FlashInfo.runH_keep;
            RamData.componentType++;
            break;  
        case 4: //电池最低温度
            
            if(g_battery_data.max_temp < 0) g_battery_data.max_temp = 0;
            if(g_battery_data.min_temp < g_battery_data.max_temp)
            {
                if(g_battery_data.min_temp < 0) 
                {
                    RamData.usage = 0;
                    break;
                }
                RamData.usage = g_battery_data.min_temp/10;
            }else
            {
                if(g_battery_data.max_temp < 0) 
                {
                    RamData.usage = 0;
                    break;
                }                
                RamData.usage = g_battery_data.max_temp/10;
            }
            RamData.componentType++;
            break;
        case 5: //电池最高温度
            if(g_battery_data.min_temp < g_battery_data.max_temp)
            {
                if(g_battery_data.max_temp < 0) 
                {
                    RamData.usage = 0;
                    break;
                }                
                RamData.usage = g_battery_data.max_temp/10;
            }else
            {
                if(g_battery_data.min_temp < 0) 
                {
                    RamData.usage = 0;
                    break;
                }                
                RamData.usage = g_battery_data.min_temp/10;
            }
            RamData.componentType++;
            break;
        case 6: //电池压差
            RamData.usage = g_battery_data.cell_max_v_difference;
            RamData.componentType++;
            break;  
        case 7: //充电次数
            RamData.usage = g_battery_data.cycle_times;
            RamData.componentType = 1;
            break;        
        default: 
            break;
    }
}
