#ifndef _CAN_MOTOR_H
#define _CAN_MOTOR_H
#include "can_drive.h"
#include "../../common/typestr.h"

#define ZrunID 0x601
#define HrunID 0x601
#define JackID 0x602
#define Jack2ID 0x603
#define flexID 0x605

#define Zrun_ID 0x1
#define Jack_ID 0x2
#define Jack2_ID 0x3

extern can_send_t CANsend;

#define MOTOR_TYPE 	            1       //电机类型 1-雷赛 2-微秒 3-步科



//华德
//#define CAN_run_KZ   (sdcopy.runZ_k*37.9f)//减速机5减速机5  直行一圈 3.14*140mm /((24/22)*5)(减速器)
//#define CAN_run_KH   (sdcopy.runH_k*38.78905f)//横行带轮28：22 减速机7  直行一圈 3.14*110mm /((28/22)*7)(减速器)
//#define CAN_run_KZ   (FlashInfo.pos_k*37.9f)//减速机5减速机5  直行一圈 3.14*140mm /((24/22)*5)(减速器)
//#define CAN_run_KH   (FlashInfo.pos_k_H*38.78905f)//横行带轮28：22 减速机7  直行一圈 3.14*110mm /((28/22)*7)(减速器)

//自研车样车
//#define CAN_run_KZ   (FlashInfo.pos_k*28.545f)     //自研子轨道3.14 *120 /（ 1*10*1.32（减速比））//sdcopy.runZ_k*28.545f  //直流无刷直行编码器系数
//#define CAN_run_KH   (FlashInfo.pos_k_H*30.634f)	//自研主轨道3.14 *120 /（ 1*10*1.23（减速比））  直流无刷横行编码器系数

//牧高迪车-标准款车
//#define CAN_run_KZ   (FlashInfo.pos_k*27.318196f)     //自研子轨道3.1415926 *120 /（ 1*10*1.38（减速比））//sdcopy.runZ_k*28.545f  //直流无刷直行编码器系数27.318196
//#define CAN_run_KH   (FlashInfo.pos_k_H*33.270849f)	//自研主轨道3.1415926 *113 /（ 1*10*1.067（减速比））  直流无刷横行编码器系数

//薄款二代车
//#define CAN_run_KZ   (FlashInfo.pos_k*27.060f)          //子轨道3.14 *106 /（ 1*12.3（减速比））//sdcopy.runZ_k*28.545f  //直流无刷直行编码器系数
//#define CAN_run_KH   (FlashInfo.pos_k_H*32.54717f)		//主轨道3.14 *120 /（ 1*10.6（减速比））  直流无刷横行编码器系数

 #define CAN_run_KZ   (FlashInfo.pos_k*27.060f)          //子轨道3.14 *106 /（ 1*12.3（减速比））//sdcopy.runZ_k*28.545f  //直流无刷直行编码器系数
 #define CAN_run_KH   (FlashInfo.pos_k_H*32.584f)		//主轨道3.14 *110 /（ 1*10.6（减速比））  直流无刷横行编码器系数
//#define CAN_run_KZ   (1.0f*27.060f)     //子轨道3.14 *106 /（ 1*12.3（减速比））//sdcopy.runZ_k*28.545f  //直流无刷直行编码器系数
//#define CAN_run_KH   (1.0f*32.584f)		//主轨道3.14 *110 /（ 1*10.6（减速比））  直流无刷横行编码器系数

#if MOTOR_TYPE == 1

 #define Zrun_handV  (FlashInfo.speedS*369360.5f)        //直行手动转速 speed=12.3*10000*FlashInfo.run_Vmax/(0.106*3.1415926);  m/s
 #define Zrun_LowV   (FlashInfo.runZ_mix_adc*369360.5f)  //直行找点转速
 #define Hrun_handV  (FlashInfo.speedC*308760.8f)        //横行点动速度10.67*10000*FlashInfo.run_a2/(0.110*3.1415926)
 #define Hrun_LowV   (FlashInfo.runH_mix_adc*308760.8f)  //横行找点转速

//#define Zrun_handV  (0.2f*369360.5f)        //直行手动转速 speed=12.3*10000*FlashInfo.run_Vmax/(0.106*3.1415926);  m/s
//#define Zrun_LowV   (0.012f*369360.5f)  //直行找点转速
//#define Hrun_handV  (0.2f*308760.8f)        //横行点动速度10.67*10000*FlashInfo.run_a2/(0.110*3.1415926)
//#define Hrun_LowV   (0.012f*308760.8f)  //横行找点转速

#endif

//函数声明
#if MOTOR_TYPE == 1
//雷赛电机
unsigned char  LS_can_wakeup(unsigned short id);
unsigned char  LS_set_add_speed(unsigned int a_speed,unsigned short id);
unsigned char  LS_set_cut_speed(unsigned int c_speed,unsigned short id);
unsigned char  LS_jog(int speed,unsigned short id);
unsigned char  LS_stop_Dece(unsigned int deceleration,unsigned short id);
unsigned char  LS_stop(unsigned char  enable,unsigned short id);
unsigned char  LS_ClearCount(unsigned short id);
unsigned char  LS_Enable(unsigned short value,unsigned short id);
unsigned char LS_ModeOne(float acc,float dec,float speed,float add,unsigned short id);
unsigned char LS_ModeTwo(float acc,float dec,float speed,float add,unsigned short id);
//网页编码器系数调节
void encode_K_adjust(void);
unsigned char LS_set_mode(unsigned short id);

#elif MOTOR_TYPE == 2


#endif



#endif//_CAN_MOTOR_H
