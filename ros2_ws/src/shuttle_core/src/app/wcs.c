#include "wcs.h"
#include "../common/fleet_state_reporter.h"

#include "../driver/can/can_motor.h"
#include "../middleware/motor.h"
#include "../driver/io/io_rec.h"
#include "../driver/can/can_drive.h"
#include "../driver/sensor/get_obstacle_dis.h"
#include "../driver/web/web_data.h"
#include "../app/web_control.h"
#include "../common/typestr.h"
#include "../driver/sensor/scan.h"
#include <unistd.h>

#define WCS_WH
strWCS WcsTrx;
// CNRecMod CN_rec;
#define WCS_W 	0x01
#define WCS_R		0x02
#define WCS_WR	0x03
#define safe


extern pthread_mutex_t RamData_mutex;


static const strWR_Data WR_Data[] =
{
//��ʶ�����ȣ��Ƿ�ȡ����Ŀ���ַ����д��־��Ȩ��
	{0x01,	2,	1, (unsigned char*)&FlashInfo.board_id,	WCS_WR,	_SAFE_FAC_},	//                      ���󳵱��           
	{0x02,	4,	0, (unsigned char*)&FlashInfo.ip_addr,	WCS_WR,	_SAFE_FAC_},	//                      ����IP             
	{0x03,	2,	1, (unsigned char*)&FlashInfo.ip_port,	WCS_WR,	_SAFE_FAC_},	//                      ���󳵶˿ں�
	{0x04,	4,	0, (unsigned char*)&FlashInfo.ip_wifi,		WCS_WR,	_SAFE_FAC_},//����wifiģ��ip
	{0x05,	4,	1, (unsigned char*)&FlashInfo.Mileage,		WCS_R,	_SAFE_FAC_},//                      ֱ�����
	{0x06,	4,	1, (unsigned char*)&FlashInfo.flex_num,	WCS_WR,	_SAFE_FAC_},	//������ʹ�ô���         ȡ�Ż�����
	{0x07,	4,	1, (unsigned char*)&FlashInfo.pos_k,	WCS_WR,	_SAFE_FAC_},	//����������ϵ��
	{0x08,	4,	1, (unsigned char*)&FlashInfo.flex_SD,	WCS_WR,	_SAFE_FAC_},	//�������              ����ԭ����ֱ�е��ת��Ȧ��
	{0x09,	4,	1, (unsigned char*)&FlashInfo.flex_DD,	WCS_WR,	_SAFE_FAC_},	//˫�����              ����ԭ���к��е��ת��Ȧ��
	{0x0a,	4,	1, (unsigned char*)&FlashInfo.flex_Up_DD,	WCS_WR,	_SAFE_FAC_},//������λ�õ������     �Ƿ������������
//	{0x0b,	2,	1, (unsigned char*)&FlashInfo.gotovalq_pu,	WCS_WR,	_SAFE_FAC_},//ȡ���ճ��ٶ�
//	{0x0c,	2,	1, (unsigned char*)&FlashInfo.back_pu,	WCS_WR,	_SAFE_FAC_},	//ȡ���ػ����ٶ�
//	{0x0d,	2,	1, (unsigned char*)&FlashInfo.gotoval_pd,	WCS_WR,	_SAFE_FAC_},//�Ż��ػ����ٶ�
//	{0x0e,	2,	1, (unsigned char*)&FlashInfo.backq_pd,	WCS_WR,	_SAFE_FAC_},	//�Ż��ջ��ٶ�
	{0x0f,	4,	1, (unsigned char*)&FlashInfo.run_Vmax,	WCS_WR,	_SAFE_FAC_},	//                      ֱ������ٶ�
	{0x10,	4,	1, (unsigned char*)&FlashInfo.run_aa,	WCS_WR,	_SAFE_FAC_},	//ֱ�мӼ��ٶ�
	{0x11,	4,	1, (unsigned char*)&FlashInfo.run_a1,	WCS_WR,	_SAFE_FAC_},	//                      ֱ�м��ٶ�
	{0x12,	4,	1, (unsigned char*)&FlashInfo.run_a2,	WCS_WR,	_SAFE_FAC_},	//                      ֱ�м��ٶ�
	{0x13,	4,	1, (unsigned char*)&FlashInfo.runH_Vmax,	WCS_WR,	_SAFE_FAC_},//                      ��������ٶ�
	{0x14,	4,	1, (unsigned char*)&FlashInfo.runH_aa,	WCS_WR,	_SAFE_FAC_},	//���мӼ��ٶ�
	{0x15,	4,	1, (unsigned char*)&FlashInfo.runH_a1,	WCS_WR,	_SAFE_FAC_},	//                      ���м��ٶ�
	{0x16,	4,	1, (unsigned char*)&FlashInfo.runH_a2,	WCS_WR,	_SAFE_FAC_},	//                      ���м��ٶ�
	{0x21,	4,	1, (unsigned char*)&FlashInfo.flex_s_omore,	WCS_WR,	_SAFE_FAC_},//��������               ��Java�ű�/��rcsϵͳ
	// {0x23,	4,	1, (unsigned char*)&Run.s,	WCS_R,	_SAFE_FAC_},//ֱ�б�������λ��
	// {0x24,	4,	1, (unsigned char*)&RunH.s,	WCS_R,	_SAFE_FAC_},//���б�����λ��
	{0x25,	4,	1, (unsigned char*)&FlashInfo.flex_s,	WCS_R,	_SAFE_FAC_},//�����������λ��
	{0x26,	4,	1, (unsigned char*)&FlashInfo.pos_k_H,	WCS_WR,	_SAFE_FAC_},	//                      ���б���������ϵ��
//	{0x27,	4,	1, (unsigned char*)&FlashInfo.flex_QR_DD,	WCS_WR,	_SAFE_FAC_},//������λ�õ������
	{0x28,	4,	1, (unsigned char*)&FlashInfo.HMileage,		WCS_R,	_SAFE_FAC_},//                      �������	
	{0x30,	4,	1, (unsigned char*)&FlashInfo.runZ_up,	WCS_WR,	_SAFE_FAC_},    //ֱ������
	{0x31,	4,	1, (unsigned char*)&FlashInfo.runZ_down,	WCS_WR,	_SAFE_FAC_},//ֱ�н���              ֱ��-�����л�����
	{0x32,	4,	1, (unsigned char*)&FlashInfo.runH_up,WCS_WR,	_SAFE_FAC_},	//������
	{0x33,	4,	1, (unsigned char*)&FlashInfo.runH_down,	WCS_WR,	_SAFE_FAC_},//���н���
	{0x34,	4,	1, (unsigned char*)&FlashInfo.speedS,WCS_WR,	_SAFE_FAC_},	//                      ֱ�е㶯ת��
	{0x35,	4,	1, (unsigned char*)&FlashInfo.speedC,WCS_WR,	_SAFE_FAC_},	//                      ���е㶯ת��
	{0x36,	2,	1, (unsigned char*)&FlashInfo.flexT,	WCS_WR,	_SAFE_FAC_},	//������Ť�ؼ��
	{0x37,	2,	1, (unsigned char*)&FlashInfo.flexTalarm,	WCS_WR,	_SAFE_FAC_},//�����汨����ֵ
	{0x38,	4,	1, (unsigned char*)&FlashInfo.DvalueS,	WCS_WR,	_SAFE_FAC_},	//                      ֱ�б������ݲ�ֵ
	{0x39,	4,	1, (unsigned char*)&FlashInfo.DvalueC,	WCS_WR,	_SAFE_FAC_},	//                      ���б������ݲ�ֵ
	{0x3a,	4,	1, (unsigned char*)&FlashInfo.runZ_mix_adc,	WCS_WR,	_SAFE_FAC_},//                      ֱ����С�ٶ�
	{0x3b,	4,	1, (unsigned char*)&FlashInfo.runH_mix_adc,	WCS_WR,	_SAFE_FAC_},//                      ������С�ٶ�	
	{0x78,	4,	0, (unsigned char*)&FlashInfo.remoteip,	WCS_WR,	_SAFE_FAC_},    //                      Զ�˷�����IP
	{0x79,	2,	1, (unsigned char*)&FlashInfo.udp_rev_port,	WCS_WR,	_SAFE_FAC_},//                      Զ�˽��ն˿�
	{0x80,	2,	1, (unsigned char*)&FlashInfo.udp_demo_port,WCS_WR,	_SAFE_FAC_},//                      Զ�˶˿�
	{0x81,	8,	0, (unsigned char*)&FlashInfo.soft_var,	WCS_R,	_SAFE_FAC_},	//�����汾��
	{0x82,	4,	0, (unsigned char*)&FlashInfo.hard_var,	WCS_R,	_SAFE_FAC_},	//Ӳ���汾��
	{0x83,	4,	0, (unsigned char*)&FlashInfo.mact_var,	WCS_R,	_SAFE_FAC_},	//��е�ͺ�
	// {0x86,	4,	1, (unsigned char*)&RamData.rtc_time,	WCS_WR,	_SAFE_FAC_},    //ʱ��
	// {0x87,	4,	1, (unsigned char*)&tfminiRec.f_val,	WCS_R,	_SAFE_FAC_},    //
	{0x90,	4,	1, (unsigned char*)&FlashInfo.runZ_s,	WCS_WR,	_SAFE_FAC_},	//ֱ���ҵ����          ���������ԭ��ת��
	{0x91,	4,	1, (unsigned char*)&FlashInfo.runH_s,	WCS_WR,	_SAFE_FAC_},	//���ж����پ���        ����������ת��
	{0x92,	4,	1, (unsigned char*)&FlashInfo.runZ_k,	WCS_WR,	_SAFE_FAC_},	//ֱ����������ϵ��
	{0x93,	4,	1, (unsigned char*)&FlashInfo.runH_k,	WCS_WR,	_SAFE_FAC_},	//������������ϵ��
	{0x94,	4,	1, (unsigned char*)&FlashInfo.runZ_s0,WCS_WR,	_SAFE_FAC_},	//ֱ����ǰ���پ���      ֱ����ǰ����ϵ��
	{0x95,	4,	1, (unsigned char*)&FlashInfo.runH_s0,WCS_WR,	_SAFE_FAC_},	//������ǰ���پ���      ������ǰ����ϵ��
	{0x96,	4,	1, (unsigned char*)&FlashInfo.runZ_keep,WCS_WR,	_SAFE_FAC_},	//ֱ�б���             ֱ��-�����л�����
	{0x97,	4,	1, (unsigned char*)&FlashInfo.runH_keep,WCS_WR,	_SAFE_FAC_},	//���б���             ����-�����л�����
	// {0x98,	4,	1, (unsigned char*)&RamData.cntarget_id,WCS_WR,	_SAFE_FAC_},	//���µ�λ��Ϣ
    // {0xa0,  4,  1, (unsigned char*)&RamData.L_Bar_postion  ,  WCS_R,  _SAFE_FAC_},//�����λ��   
    // {0xa1,  4,  1, (unsigned char*)&RamData.R_Bar_postion  ,  WCS_R,  _SAFE_FAC_},//�Ҳ���λ��   
	{0xa2,	4,	1, (unsigned char*)&FlashInfo.flex_Up_put,	WCS_WR,	_SAFE_FAC_},  //�������Ż�����
	{0xa3,	4,	1, (unsigned char*)&FlashInfo.flex_SD_put,	WCS_WR,	_SAFE_FAC_},  //����Ż�����        ����ԭ���о�����ת��Ȧ��
	{0xa4,	4,	1, (unsigned char*)&FlashInfo.flex_DD_put,	WCS_WR,	_SAFE_FAC_},  //˫��Ż�����
	{0xa5,	1,	1, (unsigned char*)&FlashInfo.anti_collision,	WCS_WR,	_SAFE_FAC_}, //                ��ײģʽ
	{0xb3,	4,	1, (unsigned char*)&g_can_data.Zrun,	WCS_R,	_SAFE_FAC_},//                                 ������ֱ�б�������λ��
	// {0xb4,	4,	1, (unsigned char*)&RunH.s,	WCS_R,	_SAFE_FAC_},    //                                 �����ֺ��б�����λ��
};


// extern unsigned char step;

//#define debug_printf 


#ifdef WCS_WH
//�人wcs�汾Э��
void WCS_TCP(void)
{
    #ifdef debug_printf
    int i;
    for(i=0; i<40; i++)  
    {
        printf("%02x ", WcsTrx.RxBuf[i]);
    }  
    printf(" \n");
    #endif    
    unsigned long Distance[2];
    unsigned short SeqNum, seqnum, flashid;
    WHRecMod *pwhR;
    WHSendMod *qS;
    pwhR = (WHRecMod*)&WcsTrx.RxBuf;//����֡��ʽ����
    qS = (WHSendMod*)&WcsTrx.ackbuf;//����֡��ʽ����
    if((WcsTrx.RxBuf[0] == 0xcd) && (WcsTrx.RxBuf[1] == 0x19) && (WcsTrx.RxBuf[2] == 0x08) && (WcsTrx.RxBuf[3] == 0x00))
    {
        #ifdef debug_printf
        printf("head error\n");
        #endif            
        WcsTrx.Command[0] = 0x86;
        WcsTrx.Command[1] = 0;
        WCS_Ack(1);
        return;
    }

    // #ifdef debug_printf
    // printf("head is right\n");
    // #endif   

    SeqNum = (unsigned short)pwhR->Sequential[1] + (unsigned short)(pwhR->Sequential[0] << 8);
    seqnum = (unsigned short)WcsTrx.Action_Sequential[1] + (unsigned short)(WcsTrx.Action_Sequential[0] << 8);
    flashid = (unsigned short)pwhR->Flash_id[1] + (unsigned short)(pwhR->Flash_id[0] << 8);
    CopyRam(pwhR->Sequential, WcsTrx.Sequential, (sizeof(pwhR->Sequential) + sizeof(pwhR->Flash_id) + sizeof(pwhR->Command)));
    RamData.debugbuf[1] = WcsTrx.Sequential[0];
    RamData.debugbuf[2] = WcsTrx.Sequential[1];
    //if(flashid != FlashInfo.board_id)
    RamData.HeartTm = 0; //��Ϊ���յ�����֡

    if((pwhR->Command[1] == 0x52) && (WcsTrx.RxBuf[7] == 0x01))
    {
        #ifdef debug_printf
        printf("WCS_Read command received\n");
        #endif                 
        WCS_Read(WcsTrx.RxBuf[7]);
        return;
    }
    if((SeqNum == 0xffff)||(SeqNum == 0))
    {
        #ifdef debug_printf
        printf("WCS_SeqNum error\n");
        #endif
        return;
    }
    // else if((flashid != FlashInfo.board_id) && (pwhR->Command[1] != 0x80))
    else if((flashid != FlashInfo.board_id) && (pwhR->Command[1] != 0x80)) //��鴩�󳵱�� need
    {
        #ifdef debug_printf
        printf("WCS_flashid error,rec id = %d, car id = %d\n", flashid, FlashInfo.board_id);
        #endif
        CopyRam("ST", qS->Command, sizeof("ST") - 1); //�������ִ�л������
        return;
        //Err_Flash_id = 1;
        //Err_orderformat = 1;
        //goto send;
//			}
//			else if(SeqNum<=seqnum)
//			{
//				CopyRam("ST",qS->Command,sizeof("ST")-1);//�������ִ�л������
//#ifndef WCS_WH
//				//Err_action_gone = 1;
//#endif
//				//Err_orderformat = 1;
//			//	goto send;
    } else if((pwhR->Command[1] > 0) && (pwhR->Command[1] < 5))
    {
        // if((RamData.run_mode == 0) || (err_total != 0))
        if(RamData.err_total != 0)
        {
            #ifdef debug_printf
            printf("WCS_in error state\n");
            #endif             
            WCS_Ack(1);
            return;
        }
        // if(RamData.report_action_end == 1)
        // {
        //     RamData.report_action_end = 0;
        // }
        pthread_mutex_lock(&RamData_mutex);
        if(RamData.run_begin != order_stop)
        {
            pthread_mutex_unlock(&RamData_mutex);
            #ifdef debug_printf
            printf("WCS_in running state\n");
            #endif
            WCS_Ack(1);
            return;
        }
        pthread_mutex_unlock(&RamData_mutex);
        // if((show_data[31] == 0) && (pwhR->Command[1] < 5)) //δ��� ��ִ�ж���
        // {
        //     WCS_Ack(1);
        //     return;
        // }
        if(SeqNum == seqnum)
        {
            #ifdef debug_printf
            printf("WCS_SeqNum repeated\n");
            #endif
            WCS_Ack(1);
            return;
        }
		CopyRam(pwhR->Sequential, WcsTrx.Action_Sequential, sizeof(pwhR->Sequential));//ָ���ŵ���λ��
        CopyRam(pwhR->Command, WcsTrx.Action_Command, sizeof(pwhR->Command));

        if(pwhR->Command[1] == 1) { //ֱ��
            motor_clear_count(ZrunID);
            CANsend.flag = 0;
			RamData.debugbuf[0] = 10;
            RamData.Last_SeqNum = SeqNum; //������һ�ζ������

            // uart_init(84,115200);
            pthread_mutex_lock(&RamData_mutex);
            RamData.task_source = SHUTTLE_TASK_SOURCE_PES;
            RamData.trajectory_active = 0;
            RamData.run_begin = order_run_front_check1;
            pthread_mutex_unlock(&RamData_mutex);
            //	RamData.run_//Err_tm2 = 0;
#if 1
            if(pwhR->Run_Z_Distance[0] & 0x80) //��ֵ
            {
                #ifdef debug_printf
                printf("pwhR->Run_Z_Distance = %x %x %x %x %x %x %x %x\n", pwhR->Run_Z_Distance[0], pwhR->Run_Z_Distance[1], pwhR->Run_Z_Distance[2], pwhR->Run_Z_Distance[3], pwhR->Run_Z_Distance[4], pwhR->Run_Z_Distance[5], pwhR->Run_Z_Distance[6], pwhR->Run_Z_Distance[7]);
                printf(" WcsTrx.RxBuf 12-19= %x %x %x %x %x %x %x %x\n", WcsTrx.RxBuf[12], WcsTrx.RxBuf[13], WcsTrx.RxBuf[14], WcsTrx.RxBuf[15], WcsTrx.RxBuf[16], WcsTrx.RxBuf[17], WcsTrx.RxBuf[18], WcsTrx.RxBuf[19]);
                #endif

                // Run.run_dir_order = 2;
                // Distance[0] = ((unsigned int)pwhR->Run_Z_Distance[3] << 24) | ((unsigned int)pwhR->Run_Z_Distance[2] << 16) | ((unsigned int)pwhR->Run_Z_Distance[1] << 8) | (unsigned int)pwhR->Run_Z_Distance[0];
                Distance[0] = ((unsigned int)pwhR->Run_Z_Distance[4] << 24) | ((unsigned int)pwhR->Run_Z_Distance[5] << 16) | ((unsigned int)pwhR->Run_Z_Distance[6] << 8) | (unsigned int)pwhR->Run_Z_Distance[7];
                CopyRam((unsigned char*)&Distance[0], WcsTrx.Distance, 4);
                Distance[0] = 0xffffffff - Distance[0] + 1;

                RamData.z_run_s_commd = -(float)Distance[0];
//					Run.run_s_commd = (float)Distance[0];
                RamData.Zrun_s_commd_record = -(float)Distance[0];
                CANsend.flag = 0;
                #ifdef debug_printf
                printf("WCS_Run_Z_Distance = %x %x\n", Distance[0], Distance[1]);
                #endif
                
                
#if CHANGE_FRONT_BACK_DIR  
                Run.run_s_commd = (float)Distance[0];
//					Run.run_s_commd = (float)Distance[0];
                RamData.Zrun_s_commd_record = (float)Distance[0];            
                Run.run_dir_order = 1;
#endif                  
               
            } else//��ֵ
            {
                #ifdef debug_printf
                printf("pwhR->Run_Z_Distance = %x %x %x %x %x %x %x %x\n", pwhR->Run_Z_Distance[0], pwhR->Run_Z_Distance[1], pwhR->Run_Z_Distance[2], pwhR->Run_Z_Distance[3], pwhR->Run_Z_Distance[4], pwhR->Run_Z_Distance[5], pwhR->Run_Z_Distance[6], pwhR->Run_Z_Distance[7]);
                printf(" WcsTrx.RxBuf 12-19= %x %x %x %x %x %x %x %x\n", WcsTrx.RxBuf[12], WcsTrx.RxBuf[13], WcsTrx.RxBuf[14], WcsTrx.RxBuf[15], WcsTrx.RxBuf[16], WcsTrx.RxBuf[17], WcsTrx.RxBuf[18], WcsTrx.RxBuf[19]);
                #endif

                // Run.run_dir_order = 1;
                Distance[0] = ((unsigned int)pwhR->Run_Z_Distance[4] << 24) | ((unsigned int)pwhR->Run_Z_Distance[5] << 16) | ((unsigned int)pwhR->Run_Z_Distance[6] << 8) | (unsigned int)pwhR->Run_Z_Distance[7];
                // RevCopyRam(pwhR->Run_Z_Distance, (unsigned char*)&Distance, 8);
                // RevCopyRam((unsigned char*)&Distance[0], WcsTrx.Distance, 4);
                RamData.z_run_s_commd = (float)Distance[0];
                // printf("DEBUG: Run.run_s_commd = %f, Distance[0] = %x ,Distance[0] = %d, \n", Run.run_s_commd, Distance[0],Distance[0]);
                // printf("Run.run_s_commd float = %f, hex_view = %08x\n", Run.run_s_commd, *(unsigned int*)&Run.run_s_commd);
//				Run.run_s_commd = -(float)Distance[0];
                RamData.Zrun_s_commd_record = (float)Distance[0];
                CANsend.flag = 0;
                #ifdef debug_printf
                printf("WCS_Run_Z_Distance = %x %x\n", Distance[0], Distance[1]);
                #endif              
                
#if CHANGE_FRONT_BACK_DIR  
                Run.run_s_commd = -(float)Distance[0];
//					Run.run_s_commd = (float)Distance[0];
                RamData.Zrun_s_commd_record = -(float)Distance[0];            
                Run.run_dir_order = 2;
#endif                       
                
            }
#endif
#if 0
				if(pwhR->Reserve1[1] == 1) //��ֵ
                {
                    Run.run_dir_order = 2;
                    RevCopyRam(pwhR->Run_Z_Distance, (unsigned char*)&Distance, 8);
                    RevCopyRam((unsigned char*)&Distance[0], WcsTrx.Distance, 4);
                    Run.run_s_commd = -(float)Distance[0];
                } else//��ֵ
                {
                    Run.run_dir_order = 1;
                    RevCopyRam(pwhR->Run_Z_Distance, (unsigned char*)&Distance, 8);
                    RevCopyRam((unsigned char*)&Distance[0], WcsTrx.Distance, 4);
                    Run.run_s_commd = (float)Distance[0];
                }
#endif
//            }
        } else if(pwhR->Command[1] == 2) { //����
            motor_clear_count(ZrunID); // ������߱�������ֵ//����
            CANsend.flag = 0;
			RamData.debugbuf[0] = 10;
            RamData.Last_SeqNum = SeqNum; //������һ�ζ������
            // uart_init(84,115200);
            pthread_mutex_lock(&RamData_mutex);
            RamData.task_source = SHUTTLE_TASK_SOURCE_PES;
            RamData.trajectory_active = 0;
            RamData.run_begin = order_run_Cross_check1;
            pthread_mutex_unlock(&RamData_mutex);
            //RamData.run_//Err_tm2 = 0;

            if(pwhR->Run_H_Distance[0] & 0x80) //��ֵ
            {
                // RunH.run_dir_order = 2;
                // RevCopyRam(pwhR->Run_H_Distance, (unsigned char*)&Distance, 8);
                // Distance[0] = ((unsigned int)pwhR->Run_Z_Distance[3] << 24) | ((unsigned int)pwhR->Run_Z_Distance[2] << 16) | ((unsigned int)pwhR->Run_Z_Distance[1] << 8) | (unsigned int)pwhR->Run_Z_Distance[0];
                Distance[0] = ((unsigned int)pwhR->Run_H_Distance[4] << 24) | ((unsigned int)pwhR->Run_H_Distance[5] << 16) | ((unsigned int)pwhR->Run_H_Distance[6] << 8) | (unsigned int)pwhR->Run_H_Distance[7];

                CopyRam((unsigned char*)&Distance[0], WcsTrx.Distance, 4);
                Distance[0] = 0xffffffff - Distance[0] + 1;
                RamData.h_run_s_commd = (float)Distance[0];
                CANsend.flag = 0;
                RamData.Hrun_s_commd_record = (float)Distance[0];

            } else//��ֵ
            {
                // RunH.run_dir_order = 1;
                // RevCopyRam(pwhR->Run_H_Distance, (unsigned char*)&Distance, 8);
                Distance[0] = ((unsigned int)pwhR->Run_H_Distance[4] << 24) | ((unsigned int)pwhR->Run_H_Distance[5] << 16) | ((unsigned int)pwhR->Run_H_Distance[6] << 8) | (unsigned int)pwhR->Run_H_Distance[7];
                RevCopyRam((unsigned char*)&Distance[0], WcsTrx.Distance, 4);
                RamData.h_run_s_commd = -(float)Distance[0];
                CANsend.flag = 0;
                RamData.Hrun_s_commd_record = -(float)Distance[0];
            }
#if 0
				if(pwhR->Reserve1[1] == 1) //��ֵ
                {
                    Run.run_dir_order = 2;
                    Change_TFIO(TF_back);
                    RevCopyRam(pwhR->Run_Z_Distance, (unsigned char*)&Distance, 8);
                    RevCopyRam((unsigned char*)&Distance[0], WcsTrx.Distance, 4);
                    RunH.run_s_commd = -(float)Distance[0];
                } else//��ֵ
                {
                    Run.run_dir_order = 1;
                    Change_TFIO(TF_front);
                    RevCopyRam(pwhR->Run_Z_Distance, (unsigned char*)&Distance, 8);
                    RevCopyRam((unsigned char*)&Distance[0], WcsTrx.Distance, 4);
                    RunH.run_s_commd = (float)Distance[0];
                }
#endif
//            GetNUM_Postion(RamData.addr_M_num, 2); //��ȡĿ�Ļ�λ
        } else if(pwhR->Command[1] == 3) {
            motor_clear_count(ZrunID);
            CANsend.flag = 0;
            RamData.Last_SeqNum = SeqNum; //������һ�ζ������
            pthread_mutex_lock(&RamData_mutex);
            if((RamData.run_begin == order_stop) || (RamData.run_begin == order_no1))
            {
                pthread_mutex_unlock(&RamData_mutex);
                // Run.run_i = 1;
                // flex_s_pre = 0;
                // RamData.flex_actionTm = 0;
                // flex_i = 0;
                // CopyRam((unsigned char*)&pwhR->ActionSide, (unsigned char*)&WcsTrx.ActionSide, 2);
                // if(pwhR->ActionSide[1] == 0x01)//������ ������ȡ��
                // {
                //     flex_dir_order = 2; //����
                //     flex_pick_put_dir = 0x04;
                //     flex_s_commd = sdcopy.flex_SD; //mm
                //     RamData.flex_DDorSD = 0;
                //     RamData.flex_checkflag = 2;
                // } else if(pwhR->ActionSide[1] == 0x02)//������ ������ȡ��
                // {
                //     flex_dir_order = 1; //����
                //     flex_pick_put_dir = 0x03;
                //     flex_s_commd = -(sdcopy.flex_SD); //mm
                //     RamData.flex_DDorSD = 0;
                //     RamData.flex_checkflag = 2;
                // } else if(pwhR->ActionSide[1] == 0x05) { //�� ������λ��ȡ��
                //     flex_dir_order = 2; //����
                //     flex_pick_put_dir = 0x04;
                //     flex_s_commd = sdcopy.flex_Up_DD; //mm
                //     RamData.flex_DDorSD = 0;
                //     RamData.flex_checkflag = 1;
                // } else if(pwhR->ActionSide[1] == 0x06) { //�ң�������λ��ȡ��
                //     flex_dir_order = 1; //����
                //     flex_pick_put_dir = 0x03;
                //     flex_s_commd = -sdcopy.flex_Up_DD;
                //     RamData.flex_DDorSD = 0;
                //     RamData.flex_checkflag = 1;
                // } else if(pwhR->ActionSide[1] == 0x8)//˫����
                // {
                //     flex_dir_order = 1; //����
                //     flex_pick_put_dir = 0x03;
                //     flex_s_commd = -(sdcopy.flex_DD); //mm
                //     RamData.flex_DDorSD = 1;
                //     RamData.flex_checkflag = 2;
                // } else if(pwhR->ActionSide[1] == 0x7)//˫����
                // {
                //     flex_dir_order = 2; //����
                //     flex_pick_put_dir = 0x04;
                //     flex_s_commd = sdcopy.flex_DD; //mm
                //     RamData.flex_DDorSD = 1;
                //     RamData.flex_checkflag = 2;
                // } else
                // {
                //     WCS_Ack(1);
                //     //Err_orderformat = 1;
                //     Alarm_state = 1;
                //     return;
                // }
                // flex_Vm = sdcopy.gotovalq_pu; //mm/s
                // flex_a = 1000; //mm/ss
                // flex_s_s0 = 0.5f * flex_a * pow((flex_Vm / flex_a), 2) * 2; //300;//mm
                RamData.jack_pick_put = 3;
				// step = 0;
                pthread_mutex_lock(&RamData_mutex);
                RamData.run_begin = order_jack;
                pthread_mutex_unlock(&RamData_mutex);
            }
        } else if(pwhR->Command[1] == 4) {
			// step = 0;
            motor_clear_count(ZrunID);
            CANsend.flag = 0;
            RamData.Last_SeqNum = SeqNum; //������һ�ζ������

            // Run.run_i = 1;
            pthread_mutex_lock(&RamData_mutex);
            RamData.run_begin = order_jack;
            pthread_mutex_unlock(&RamData_mutex);
            // RamData.flex_actionTm = 0;
            // CopyRam((unsigned char*)&pwhR->ActionSide, (unsigned char*)&WcsTrx.ActionSide, 2);
            // if(pwhR->ActionSide[1] == 3)//������ �����ϷŻ�
            // {
            //     flex_dir_order = 2; //����
            //     flex_pick_put_dir = 0x04;
            //     flex_s_commd = FlashInfo.flex_SD_put; //mm
            //     RamData.flex_DDorSD = 0;
            //     RamData.flex_checkflag = 2;
            // } else if(pwhR->ActionSide[1] == 4)//������ �����ϷŻ�
            // {
            //     flex_dir_order = 1; //����
            //     flex_pick_put_dir = 0x03;
            //     flex_s_commd = -(FlashInfo.flex_SD_put); //mm
            //     RamData.flex_DDorSD = 0;
            //     RamData.flex_checkflag = 2;
            // } else if(pwhR->ActionSide[1] == 10)//˫����
            // {
            //     flex_dir_order = 1; //����
            //     flex_pick_put_dir = 0x03;
            //     flex_s_commd = -(FlashInfo.flex_DD_put); //mm
            //     RamData.flex_DDorSD = 1;
            //     RamData.flex_checkflag = 2;
            // } else if(pwhR->ActionSide[1] == 9)//˫����
            // {
            //     flex_dir_order = 2; //����
            //     flex_pick_put_dir = 0x04;
            //     flex_s_commd = FlashInfo.flex_DD_put; //mm
            //     RamData.flex_DDorSD = 1;
            //     RamData.flex_checkflag = 2;
            // } else if(pwhR->ActionSide[1] == 12)//�������� �Ż�
            // {
            //     flex_dir_order = 1; //����
            //     flex_pick_put_dir = 0x03;
            //     flex_s_commd = -(sdcopy.flex_Up_put); //mm
            //     RamData.flex_DDorSD = 1;
            //     RamData.flex_checkflag = 1;
            // } else if(pwhR->ActionSide[1] == 11)//�������� �Ż�
            // {
            //     flex_dir_order = 2; //����
            //     flex_pick_put_dir = 0x04;
            //     flex_s_commd = sdcopy.flex_Up_put; //mm
            //     RamData.flex_DDorSD = 1;
            //     RamData.flex_checkflag = 1;
            // } else {
            //     WCS_Ack(1);
            //     //Err_orderformat = 1;
            //     Alarm_state = 1;
            //     return;
            // }
            // flex_Vm = sdcopy.gotoval_pd; //mm/s
            // flex_a = 1000; //mm/ss
            // flex_s_s0 = 0.5f * flex_a * pow((flex_Vm / flex_a), 2) * 2; //300;//mm
            RamData.jack_pick_put = 4;
           

        }
        RamData.report_action_end = 1;
        CANsend.flag = 0;
        flash_working = 1;

        pthread_mutex_lock(&RamData_mutex);
        printf("RamData.run_begin = %d\n", RamData.run_begin);
        pthread_mutex_unlock(&RamData_mutex);
        printf("RamData.z_run_s_commd = %f\n", RamData.z_run_s_commd);
        printf("RamData.h_run_s_commd = %f\n", RamData.h_run_s_commd);

#ifdef FATFSenble
//       up_wcsrecord(WcsTrx.RxBuf, 0, sizeof(v4RecMod));
#endif
    } else if(pwhR->Command[1] == 5) { //��ϸ��������
        CopyRam(pwhR->Sequential, WcsTrx.ST_Sequential, sizeof(pwhR->Sequential));
        WCS_report_err(1);
        return;
    } else if(pwhR->Command[1] == 6) { //������������
        CopyRam(pwhR->Sequential, WcsTrx.ST_Sequential, sizeof(pwhR->Sequential));
        WCS_report_err(0);
        return;
    } else if(pwhR->Command[1] == 0x57) { //д����
        CopyRam(pwhR->Sequential, WcsTrx.ST_Sequential, sizeof(pwhR->Sequential));
        CopyRam(pwhR->Command, WcsTrx.Action_Command, sizeof(pwhR->Command));

        WCS_Write(WcsTrx.RxBuf[7]);
        return;
    } else if(pwhR->Command[1] == 0x52) { //������
        if(RamData.report_action_end == 1)
        {
            RamData.report_action_end = 0;
        }
        CopyRam(pwhR->Sequential, WcsTrx.ST_Sequential, sizeof(pwhR->Sequential));
        CopyRam(pwhR->Command, WcsTrx.Action_Command, sizeof(pwhR->Command));
        WCS_Read(WcsTrx.RxBuf[7]);
        return;
    } else if(pwhR->Command[1] == 0x80) { //����
        // NVIC_SystemReset();
        return;
    } else if(pwhR->Command[1] == 0x81) { //У׼ģʽ
        if(RamData.ctrol_follow)
        {   //WCS_Ack(1);
            return;
        }
        // if(RamData.Dac_check_mode)
        // {
        //     RamData.Dac_check_mode = 0;
        // } else {
        //     RamData.Dac_check_mode = 1;
        // }
        return;
    } else if(pwhR->Command[1] == 0x82) { //����ģʽ
        // if(RamData.Dac_check_mode)
        {
            WCS_Ack(1);
            return;
        }
        if(RamData.ctrol_follow)
        {
            RamData.ctrol_follow = 0;
        } else {
            RamData.ctrol_follow = 1;
            // RamData.modechg_tm = 20;
        }
        return;
    } else if(pwhR->Command[1] == 0x83) { //����־
#ifdef FATFSenble
        up_wcsrecord(WcsTrx.RxBuf, 0, sizeof(v4RecMod));
#endif
        // RamData.rec_cnt = FlashInfo.lseekrec / (sizeof(strWcsRecord) * 2);
        // if(RamData.rec_cnt == FlashInfo.lseekrec / (sizeof(strWcsRecord) * 2))
        // {
        //     //WCS_Ack(1);
        //     return;
        // }
        WCS_Ack(0);
    } else if(pwhR->Command[1] == 0x84) { //�ָ���������
        // factory_mode();
        // WCS_Ack(0);
    } else if(pwhR->Command[1] == 0x85) { //��ײģʽ����
        //factory_mode();
        if(RamData.obstacle_mode)
        {
            RamData.obstacle_mode = 0;
        } else {
            RamData.obstacle_mode = 1;
            // RamData.modechg_tm = 40;
        }
        WCS_Ack(0);
    } else if(pwhR->Command[1] == 0x86) { //�ָ�udp�����ϱ�
        RamData.report_enble = 0;
        //WCS_Ack(0);
    } else if(pwhR->Command[1] == 0x87) { //udp~�л�
        //RamData.report_enble = 0;
        if(FlashInfo.TCP_UDP_type == 0)
        {
            FlashInfo.TCP_UDP_type = 1;
        } else {
            FlashInfo.TCP_UDP_type = 0;
        }
        // upFlashinfo_data((unsigned char*)&FlashInfo.TCP_UDP_type-(unsigned char*)&FlashInfo.MakeTime,(unsigned char*)&FlashInfo.TCP_UDP_type,sizeof(FlashInfo.TCP_UDP_type));
        // NVIC_SystemReset();
    } else {
        //Err_orderformat = 1;
        WCS_report_err(1);
        return;
    }
//			WcsTrx.RxCnt =0;
    CopyRam(pwhR->Sequential, qS->Sequential, (sizeof(qS->Sequential) + sizeof(qS->Flash_id) + sizeof(qS->Command)));
    //ָ��״̬�������ֽ�
    qS->Order_state[0] = 0;
    qS->Order_state[1] = 1;
    //���ϱ�ţ������ֽ�
    // qS->Err_num[0] = 0;
    // qS->Err_num[1] = 0;
    WcsTrx.ackLen = 10;
    // if(tcp_server_flag & 1 << 5) //�Ƿ�������?
    // {
    //     tcp_server_flag |= 1 << 4; //���Ҫ��������
    // }
}
#else

#endif

void WCS_Write(unsigned char cmd)
{

    unsigned char i;
    //���ұ�ʶ��
    for(i = 0; i < (sizeof(WR_Data) / sizeof(strWR_Data)); i++)
    {
        if(cmd == WR_Data[i].cmd)
        {
            break;
        }
    }
    if(i > (sizeof(WR_Data) / sizeof(strWR_Data))) //δ�ҵ���ʶ��
    {
        //	WCS_Ack(1);
        return;
    } else
    {
			CopyRam((unsigned char*)&WcsTrx.RxBuf[8], WR_Data[i].pData, WR_Data[i].len);
			// upFlashinfo_data(WR_Data[i].pData-(unsigned char*)&FlashInfo.MakeTime,WR_Data[i].pData,WR_Data[i].len);
        //�����޸�
			WCS_Ack(0);//
			if((WR_Data[i].cmd >= 0x0f) && (WR_Data[i].cmd <= 0x16)) //����ٶȸ���
			{

			} else if(WR_Data[i].cmd == 0x86)
			{
					// GetCntTime((unsigned char*)&RamData.RTCTIME[time_year], RamData.rtc_time);
					// RamData.RTCTIME[time_week] = GetWeek(RamData.rtc_time);
					// RTC_Set_Time(RamData.RTCTIME[time_hour], RamData.RTCTIME[time_min], RamData.RTCTIME[time_sec], RamData.RTCTIME[time_ampm]);
					// RTC_Set_Date(RamData.RTCTIME[time_year], RamData.RTCTIME[time_month], RamData.RTCTIME[time_day], RamData.RTCTIME[time_week]);
			} else if(WR_Data[i].cmd == 0x78)
			{
					// udp_demo_set_remoteip();//��ѡ��IP
			}
			return;
    }
}
void WCS_Read(unsigned char cmd)
{
    unsigned char sendnum = 0;
    unsigned char i, j;
    for(i = 0; i < 3; i++)
    {
        WcsTrx.ackbuf[sendnum++] = 0xfe;
    }
    //���+id+������
    CopyRam(WcsTrx.Sequential, (unsigned char*)&WcsTrx.ackbuf[sendnum], (sizeof(WcsTrx.Sequential) + sizeof(WcsTrx.Flash_id) + sizeof(WcsTrx.Command)));
    sendnum += sizeof(WcsTrx.Sequential) + sizeof(WcsTrx.Flash_id) + sizeof(WcsTrx.Command);

    //���ұ�ʶ��
    for(i = 0; i < (sizeof(WR_Data) / sizeof(strWR_Data)); i++)
    {
        if(cmd == WR_Data[i].cmd)
        {
            break;
        }
    }
    if(i >= (sizeof(WR_Data) / sizeof(strWR_Data))) //δ�ҵ���ʶ��
    {
//		WCS_Ack(1);
        return;
    } else
    {
        WcsTrx.ackbuf[sendnum++] = 0;
        WcsTrx.ackbuf[sendnum++] = cmd;
        if(WR_Data[i].rec == 1) {
            RevCopyRam(WR_Data[i].pData, (unsigned char*)&WcsTrx.ackbuf[sendnum], WR_Data[i].len);
        } else
        {
            CopyRam(WR_Data[i].pData, (unsigned char*)&WcsTrx.ackbuf[sendnum], WR_Data[i].len);
        }
        sendnum += WR_Data[i].len;
        for(j = WR_Data[i].len ; j < 4; j++)
        {
            WcsTrx.ackbuf[sendnum++] = 0;//���ݲ���
        }
        WcsTrx.ackLen = sendnum;
    }
    // if((tcp_server_flag & 1 << 5) || (RamData.report_enble == 1)) //�Ƿ�������?
    // {
    //     tcp_server_flag |= 1 << 4; //���Ҫ�������� Ӧ���ϱ�
    // }
}
void WCS_Send(unsigned char *buf, unsigned char len)
{
    unsigned char i;

    for(i = 0; i < len; i++)
    {
//		UART4->DR=buf[i];
//		while((UART4->SR&0X40)==0);//�ȴ����ͽ���
//		buf[i] = 0;
    }
//	for(i=0;i<30;i++)
//	{
//		WcsTrx.TxBuf[i]=0;
//	}
}
void WCS_SendFE(void)
{
    // unsigned char i;
    // for(i = 0; i < 3; i++)
    // {
    //     UART4->DR = 0xfe;
    //     while((UART4->SR & 0X40) == 0); //�ȴ����ͽ���
    // }
}
#ifdef WCS_WH
void WCS_Ack(unsigned char type)
{
    unsigned char sendnum = 0;
	RamData.report_action_endTm = 0;
    CopyRam(WcsTrx.Action_Sequential, (unsigned char*)&WcsTrx.ackbuf[sendnum], sizeof(WcsTrx.Action_Sequential));
    sendnum += sizeof(WcsTrx.Sequential);
    CopyRam(WcsTrx.Flash_id, (unsigned char*)&WcsTrx.ackbuf[sendnum], sizeof(WcsTrx.Flash_id));
    sendnum += sizeof(WcsTrx.Flash_id);
    CopyRam(WcsTrx.Action_Command, (unsigned char*)&WcsTrx.ackbuf[sendnum], sizeof(WcsTrx.Command));
    sendnum += sizeof(WcsTrx.Command);
    //ָ��״̬ �����ֽ�
    if(type == 0)
    {
        WcsTrx.ackbuf[sendnum++] = 0;
        WcsTrx.ackbuf[sendnum++] = 3;//ָ�����
        if(RamData.run_begin == 0)
        {
            flash_working = 0;
        } else {
            flash_working = 1;
        }

    } else if(type == 1)
    {
        WcsTrx.ackbuf[sendnum++] = 0;
        WcsTrx.ackbuf[sendnum++] = 2;//�쳣
    } else if(type == 2)
    {
        WcsTrx.ackbuf[sendnum++] = 0;
        WcsTrx.ackbuf[sendnum++] = 1;//
    }
    //���ϱ�� 2���ֽ�
    WcsTrx.ackbuf[sendnum++] = 0;
    WcsTrx.ackbuf[sendnum++] = 0;
    WcsTrx.ackLen = sendnum;
    // if((tcp_server_flag & 1 << 5) || (RamData.report_enble == 1)) //�Ƿ�������?
    // {
    //     tcp_server_flag |= 1 << 4; //���Ҫ�������� Ӧ���ϱ�
    // }
}
void WCS_report_st(unsigned char mode)
{
    unsigned char num;
    int i;
    unsigned long ScanQR;
    num = 0;
    ScanQR = 0;
    if(mode == 0) {
        WcsTrx.TxBuf[num++] = 0x03;//WcsTrx.Sequential[0];
        WcsTrx.TxBuf[num++] = 0xe8;//WcsTrx.Sequential[1];
        WcsTrx.TxBuf[num++] = (unsigned char)FlashInfo.board_id >> 8;
        WcsTrx.TxBuf[num++] = (unsigned char)FlashInfo.board_id;
        WcsTrx.TxBuf[num++] = 0x53;//'S'
        WcsTrx.TxBuf[num++] = 0x54;//'T'
        WcsTrx.TxBuf[num++] = 0;
        WcsTrx.TxBuf[num++] = RamData.run_mode ? 2 : 1; //״̬ ���ֶ� or �Զ�
        WcsTrx.TxBuf[num++] = RamData.sysState_st;		//��Ϣ 2���ֽ�
        WcsTrx.TxBuf[num++] = 0;
    } else if(mode == 1)
    {
        WcsTrx.TxBuf[num++] = 0x07;//WcsTrx.Sequential[0];
        WcsTrx.TxBuf[num++] = 0xd0;//WcsTrx.Sequential[1];
        WcsTrx.TxBuf[num++] = (unsigned char)FlashInfo.board_id >> 8;
        WcsTrx.TxBuf[num++] = (unsigned char)FlashInfo.board_id;
        WcsTrx.TxBuf[num++] = 0x52;//'R'
        WcsTrx.TxBuf[num++] = 0x42;//'B'
        for(i = 8; i >= 0; i--)
        {
            // ScanQR += (unsigned long)(scan.QR_buf[i] - 0x30) * (pow(10, (8 - i)));//����ֵ��� 1+10+100+1000+������
        }
        WcsTrx.TxBuf[num++] = ScanQR >> 24; //1
        WcsTrx.TxBuf[num++] = ScanQR >> 16;
        WcsTrx.TxBuf[num++] = ScanQR >> 8;
        WcsTrx.TxBuf[num++] = ScanQR;
    }
    WcsTrx.TxLen = num;
    // if(tcp_server_flag & 1 << 5) //�Ƿ�������?
    // {
    //     tcp_server_flag |= 1 << 7; //���Ҫ�������� �����ϱ�
    // }
}
void WCS_report_err(unsigned char mode)
{
    unsigned char num, i;
    num = 0;
    WcsTrx.ackbuf[num++] = WcsTrx.ST_Sequential[0];
    WcsTrx.ackbuf[num++] = WcsTrx.ST_Sequential[1];
    WcsTrx.ackbuf[num++] = (unsigned char)FlashInfo.board_id >> 8;
    WcsTrx.ackbuf[num++] = (unsigned char)FlashInfo.board_id;
    if(mode == 0)
    {
        WcsTrx.ackbuf[num++] = 0x53;//'S'
        WcsTrx.ackbuf[num++] = 0x54;//'T'
        WcsTrx.ackbuf[num++] = 0;
        WcsTrx.ackbuf[num++] = RamData.run_mode ? 2 : 1; //״̬ ���ֶ� or �Զ�
        WcsTrx.ackbuf[num++] = 0;		//��Ϣ 2���ֽ�
        WcsTrx.ackbuf[num++] = RamData.sysState_st;
    } else
    {
        WcsTrx.ackbuf[num++] = 0x53;//'S'
        WcsTrx.ackbuf[num++] = 0x44;//'D'
        //״̬ ���ֶ� or �Զ�
        WcsTrx.ackbuf[num++] = 0;
        WcsTrx.ackbuf[num++] = RamData.run_mode ? 2 : 1;
        //��Ϣ �����ֽ�
        WcsTrx.ackbuf[num++] = RamData.sysState_st;
        WcsTrx.ackbuf[num++] = 0;
        //״̬λͼ //8���ֽ�
        for(i = 0; i < 8; i++) 
		{
            WcsTrx.ackbuf[num++] = RamData.sysState[i];
        }
        //Ԥ����Ϣ 4�������ֽ�
        WcsTrx.ackbuf[num++] = (unsigned char)RamData.Last_SeqNum >> 8;
        WcsTrx.ackbuf[num++] = (unsigned char)RamData.Last_SeqNum;
        for(i = 0; i < 6; i++) {
            WcsTrx.ackbuf[num++] = 0;
        }
        //����λͼ 48���ֽ�
        for(i = 0; i < 48; i++)
        {
            WcsTrx.ackbuf[num++] = RamData.Err_state[i];
        }
    }

    WcsTrx.ackLen = num;
    // if(tcp_server_flag & 1 << 5) //�Ƿ�������?
    // {
    //     tcp_server_flag |= 1 << 4; //���Ҫ�������� Ӧ���ϱ�
    // }
}
#else
void WCS_Ack(unsigned char type)
{
    unsigned char i;
    unsigned char sendnum = 0;
    for(i = 0; i < 3; i++)
    {
        WcsTrx.ackbuf[sendnum++] = 0xfe;
    }
    CopyRam(WcsTrx.Sequential, (unsigned char*)&WcsTrx.ackbuf[sendnum], (sizeof(WcsTrx.Sequential) + sizeof(WcsTrx.Flash_id) + sizeof(WcsTrx.Command)));
    sendnum += sizeof(WcsTrx.Sequential) + sizeof(WcsTrx.Flash_id) + sizeof(WcsTrx.Command);
    if(type == 0)
    {
        CopyRam("OK", (unsigned char*)&WcsTrx.ackbuf[sendnum], sizeof("OK") - 1);
        sendnum += sizeof("OK") - 1;
        WcsTrx.ackbuf[sendnum++] = 0;
        WcsTrx.ackbuf[sendnum++] = 0;
    } else if(type == 1)
    {
        CopyRam("NK", (unsigned char*)&WcsTrx.ackbuf[sendnum], sizeof("NK") - 1);
        sendnum += sizeof("NK") - 1;
        CopyRam(RamData.NK_State, (unsigned char*)&WcsTrx.ackbuf[sendnum], sizeof(RamData.NK_State));
        sendnum += sizeof(RamData.NK_State);
    }
    WcsTrx.ackLen = sendnum;
    if(tcp_server_flag & 1 << 5) //�Ƿ�������?
    {
        tcp_server_flag |= 1 << 4; //���Ҫ�������� Ӧ���ϱ�
    }
}
void WCS_report_err(unsigned char mode)
{
    unsigned char num;
    num = 0;
    WcsTrx.ackbuf[num++] = WcsTrx.Sequential[0];
    WcsTrx.ackbuf[num++] = WcsTrx.Sequential[1];
    WcsTrx.ackbuf[num++] = 0x00;
    WcsTrx.ackbuf[num++] = 0x01;
    if(mode == 0)
    {
        WcsTrx.ackbuf[num++] = 0x53;//'S'
        WcsTrx.ackbuf[num++] = 0x54;//'T'
    } else
    {
        WcsTrx.ackbuf[num++] = 0x53;//'S'
        WcsTrx.ackbuf[num++] = 0x44;//'D'
    }
    WcsTrx.ackbuf[num++] = 0x4D;//'M'
    WcsTrx.ackbuf[num++] = 0x41;//'A'
    WcsTrx.ackbuf[num++] = RamData.sysState_st;//information
    WcsTrx.ackbuf[num++] =  0;
//	if(mode ==1)
//	{
//		for(i=0;i<30;i++)
//		{
//			WcsTrx.ackbuf[0] = RamData.sysState[i];
//		}
//	}
    WcsTrx.ackLen = num;
    if(tcp_server_flag & 1 << 5) //�Ƿ�������?
    {
        tcp_server_flag |= 1 << 4; //���Ҫ�������� Ӧ���ϱ�
    }
}
#endif
#ifdef FATFSenble


void RTC_reset_lseekrec(void)
{
	// RTC_Get_Date((unsigned char*)&RamData.RTCTIME[time_year], (unsigned char*)&RamData.RTCTIME[time_month], (unsigned char*)&RamData.RTCTIME[time_day], (unsigned char*)&RamData.RTCTIME[time_week]);
	// RTC_Get_Time((unsigned char*)&RamData.RTCTIME[time_hour], (unsigned char*)&RamData.RTCTIME[time_min], (unsigned char*)&RamData.RTCTIME[time_sec], (unsigned char*)&RamData.RTCTIME[time_ampm]);
	// RamData.rtc_time = GetbcdTime((unsigned char*)&RamData.RTCTIME[time_year]);
	// if((RamData.RTCTIME[time_hour] == 0) && (RamData.RTCTIME[time_min] == 0) && (RamData.RTCTIME[time_sec] == 0))
	{
		// FlashInfo.lseekrec = 0;
		// upFlashinfo_data((unsigned char*)&FlashInfo.lseekrec-(unsigned char*)&FlashInfo.MakeTime,(unsigned char*)&FlashInfo.lseekrec,sizeof(FlashInfo.lseekrec));
	}
}
//�ϴ���¼ֵsd��
unsigned char up_wcsrecord(unsigned char *buf, unsigned char type, unsigned char len)
{
//    unsigned char res_sd, i;
//    u32 lseek;
//    unsigned char bcd_time[6];
//    //�����ڼ�¼��־
//    if(RamData.RTCTIME[time_day] == 1) {
//        res_sd = mf_open("0:record1.txt", FA_OPEN_ALWAYS | FA_WRITE);
//    }
//    else if(RamData.RTCTIME[time_day] == 2)	{
//        res_sd = mf_open("0:record2.txt", FA_OPEN_ALWAYS | FA_WRITE);
//    }
//    else if(RamData.RTCTIME[time_day] == 3)	{
//        res_sd = mf_open("0:record3.txt", FA_OPEN_ALWAYS | FA_WRITE);
//    }
//    else if(RamData.RTCTIME[time_day] == 4)	{
//        res_sd = mf_open("0:record4.txt", FA_OPEN_ALWAYS | FA_WRITE);
//    }
//    else if(RamData.RTCTIME[time_day] == 5)	{
//        res_sd = mf_open("0:record5.txt", FA_OPEN_ALWAYS | FA_WRITE);
//    }
//    else if(RamData.RTCTIME[time_day] == 6)	{
//        res_sd = mf_open("0:record6.txt", FA_OPEN_ALWAYS | FA_WRITE);
//    }
//    else if(RamData.RTCTIME[time_day] == 7)	{
//        res_sd = mf_open("0:record7.txt", FA_OPEN_ALWAYS | FA_WRITE);
//    }
//    else if(RamData.RTCTIME[time_day] == 8)	{
//        res_sd = mf_open("0:record8.txt", FA_OPEN_ALWAYS | FA_WRITE);
//    }
//    else if(RamData.RTCTIME[time_day] == 9)	{
//        res_sd = mf_open("0:record9.txt", FA_OPEN_ALWAYS | FA_WRITE);
//    }
//    else if(RamData.RTCTIME[time_day] == 10) {
//        res_sd = mf_open("0:record10.txt", FA_OPEN_ALWAYS | FA_WRITE);
//    }
//    else if(RamData.RTCTIME[time_day] == 11) {
//        res_sd = mf_open("0:record11.txt", FA_OPEN_ALWAYS | FA_WRITE);
//    }
//    else if(RamData.RTCTIME[time_day] == 12) {
//        res_sd = mf_open("0:record12.txt", FA_OPEN_ALWAYS | FA_WRITE);
//    }
//    else if(RamData.RTCTIME[time_day] == 13) {
//        res_sd = mf_open("0:record13.txt", FA_OPEN_ALWAYS | FA_WRITE);
//    }
//    else if(RamData.RTCTIME[time_day] == 14) {
//        res_sd = mf_open("0:record14.txt", FA_OPEN_ALWAYS | FA_WRITE);
//    }
//    else if(RamData.RTCTIME[time_day] == 15) {
//        res_sd = mf_open("0:record15.txt", FA_OPEN_ALWAYS | FA_WRITE);
//    }
//    else if(RamData.RTCTIME[time_day] == 16) {
//        res_sd = mf_open("0:record16.txt", FA_OPEN_ALWAYS | FA_WRITE);
//    }
//    else if(RamData.RTCTIME[time_day] == 17) {
//        res_sd = mf_open("0:record17.txt", FA_OPEN_ALWAYS | FA_WRITE);
//    }
//    else if(RamData.RTCTIME[time_day] == 18) {
//        res_sd = mf_open("0:record18.txt", FA_OPEN_ALWAYS | FA_WRITE);
//    }
//    else if(RamData.RTCTIME[time_day] == 19) {
//        res_sd = mf_open("0:record19.txt", FA_OPEN_ALWAYS | FA_WRITE);
//    }
//    else if(RamData.RTCTIME[time_day] == 20) {
//        res_sd = mf_open("0:record20.txt", FA_OPEN_ALWAYS | FA_WRITE);
//    }
//    else if(RamData.RTCTIME[time_day] == 21) {
//        res_sd = mf_open("0:record21.txt", FA_OPEN_ALWAYS | FA_WRITE);
//    }
//    else if(RamData.RTCTIME[time_day] == 22) {
//        res_sd = mf_open("0:record22.txt", FA_OPEN_ALWAYS | FA_WRITE);
//    }
//    else if(RamData.RTCTIME[time_day] == 23) {
//        res_sd = mf_open("0:record23.txt", FA_OPEN_ALWAYS | FA_WRITE);
//    }
//    else if(RamData.RTCTIME[time_day] == 24) {
//        res_sd = mf_open("0:record24.txt", FA_OPEN_ALWAYS | FA_WRITE);
//    }
//    else if(RamData.RTCTIME[time_day] == 25) {
//        res_sd = mf_open("0:record25.txt", FA_OPEN_ALWAYS | FA_WRITE);
//    }
//    else if(RamData.RTCTIME[time_day] == 26) {
//        res_sd = mf_open("0:record26.txt", FA_OPEN_ALWAYS | FA_WRITE);
//    }
//    else if(RamData.RTCTIME[time_day] == 27) {
//        res_sd = mf_open("0:record27.txt", FA_OPEN_ALWAYS | FA_WRITE);
//    }
//    else if(RamData.RTCTIME[time_day] == 28) {
//        res_sd = mf_open("0:record28.txt", FA_OPEN_ALWAYS | FA_WRITE);
//    }
//    else if(RamData.RTCTIME[time_day] == 29) {
//        res_sd = mf_open("0:record29.txt", FA_OPEN_ALWAYS | FA_WRITE);
//    }
//    else if(RamData.RTCTIME[time_day] == 30) {
//        res_sd = mf_open("0:record30.txt", FA_OPEN_ALWAYS | FA_WRITE);
//    }
//    else if(RamData.RTCTIME[time_day] == 31) {
//        res_sd = mf_open("0:record31.txt", FA_OPEN_ALWAYS | FA_WRITE);
//    }
//    if(res_sd)
//    {
//        //Err_sdcard = 1;
//        return 0;
//    }

//#if 0//��hex�洢
//    //��¼ʱ��
//    mf_write((unsigned char*)&RamData.RealTime, sizeof(RamData.RealTime));
//    mf_lseek(lseek + sizeof(RamData.RealTime));
//    lseek += sizeof(RamData.RealTime);
//    //��¼���
//    mf_write(WcsTrx.Sequential, sizeof(WcsTrx.Sequential));
//    mf_lseek(lseek + sizeof(WcsTrx.Sequential));
//    lseek += sizeof(WcsTrx.Sequential);
//    //��¼����
//    mf_write((unsigned char*)&type, sizeof(type));
//    mf_lseek(lseek + sizeof(type));
//    lseek += sizeof(type);
//    //��¼����
//    mf_write(buf, len);
//    mf_lseek(lseek + len);
//    lseek += len;

//    //����
//    for(i = 0; i < (30 - len); i++)
//    {
//        mf_putc(0);
//        mf_lseek(lseek + 1);
//        lseek += 1;
//    }
//    mf_close();
//#else //���ַ����洢
//    //��¼ʱ��
//    lseek = FlashInfo.lseekrec;
//    mf_lseek(lseek);
//    for(i = 0; i < 6; i++)
//    {
//        bcd_time[i] = HEX2BCD(RamData.RTCTIME[i]);
//    }
//    hex_str((unsigned char*)&bcd_time, sizeof(bcd_time), Rec_str);
//    mf_write(Rec_str, sizeof(bcd_time) * 2);
//    mf_lseek(lseek + sizeof(bcd_time) * 2);
//    lseek += sizeof(bcd_time) * 2;

//    //��¼���
//    hex_str(buf, sizeof(WcsTrx.Sequential), Rec_str);
//    mf_write(Rec_str, sizeof(WcsTrx.Command) * 2);
//    mf_lseek(lseek + sizeof(WcsTrx.Command) * 2);
//    lseek += sizeof(WcsTrx.Command) * 2;

//    //��¼������
//    hex_str(WcsTrx.Command, sizeof(WcsTrx.Command), Rec_str);
//    mf_write(Rec_str, sizeof(WcsTrx.Command) * 2);
//    mf_lseek(lseek + sizeof(WcsTrx.Command) * 2);
//    lseek += sizeof(WcsTrx.Command) * 2;
//    //��¼����
//    hex_str((unsigned char*)&WcsTrx.ActionSide, sizeof(WcsTrx.ActionSide), Rec_str);
//    mf_write(Rec_str, sizeof(WcsTrx.ActionSide) * 2);
//    mf_lseek(lseek + sizeof(WcsTrx.ActionSide) * 2);
//    lseek += sizeof(WcsTrx.ActionSide) * 2;
//    //����

//    hex_str((unsigned char*)&WcsTrx.Distance, sizeof(WcsTrx.Distance), Rec_str);
//    mf_write(Rec_str, sizeof(WcsTrx.Distance) * 2);
//    mf_lseek(lseek + sizeof(WcsTrx.Distance) * 2);
//    lseek += sizeof(WcsTrx.Distance) * 2;
//    //��ǰ״̬
//    hex_str((unsigned char*)&RamData.sysState_st, sizeof(RamData.sysState_st), Rec_str);
//    mf_write(Rec_str, sizeof(RamData.sysState_st) * 2);
//    mf_lseek(lseek + sizeof(RamData.sysState_st) * 2);
//    lseek += sizeof(RamData.sysState_st) * 2;
//		

////	//����
////	if(len<30)
////	{
////		for(i=0;i<(40-len);i++)
////		{
////			data_u =0;
////			hex_str((unsigned char*)&data_u,sizeof(data_u),Rec_str);
////			mf_write(Rec_str,sizeof(data_u)*2);
////			mf_lseek(lseek+sizeof(data_u)*2);
////			lseek += sizeof(data_u)*2;
////		}
////	}
//    mf_puts("\r\n");
//    mf_lseek(lseek + sizeof("\r\n") - 1);
//    lseek += sizeof("\r\n") - 1;
//    mf_close();
//#endif
//    //����ƫ����
//    FlashInfo.lseekrec = lseek;
//    upFlashinfo_data((unsigned char*)&FlashInfo.lseekrec-(unsigned char*)&FlashInfo.MakeTime,(unsigned char*)&FlashInfo.lseekrec,sizeof(FlashInfo.lseekrec));
//    return 1;

    return 0;
}

//��sd����ȡ��¼
unsigned char read_wcsrecord(unsigned char *buf, unsigned char lastnum)
{
    // unsigned char res_sd;
    // u32 lseek;
    // if(lastnum > FlashInfo.lseekrec / sizeof(strWcsRecord))
    //     return 0;
    // lseek = FlashInfo.lseekrec - lastnum * sizeof(strWcsRecord); //��ȡ��ȡ��¼��ƫ����
    // //���ļ�
    // res_sd = mf_open("0:record.txt", FA_OPEN_EXISTING | FA_READ);
    // if(res_sd)
    // {
    //     //Err_sdcard = 1;
    //     return 0;
    // }
    // //������
    // fatbuf = buf;
    // mf_lseek(lseek);
    // mf_read(sizeof(strWcsRecord));
    // mf_close();
    return 1;
}

#endif