#ifndef _TYPESTR_H
#define _TYPESTR_H
#include "pthread.h"
#include "../driver/can/can_drive.h"
#include "../middleware/motor.h"
#include "../driver/io/io_rec.h"
#include "../driver/sensor/get_obstacle_dis.h"
#include "../driver/web/web_data.h"
#include "../app/web_control.h"
#include "../driver/sensor/scan.h"
#include "../driver/battery/battery.h"
#include <unistd.h>








/**
 * @brief 扫码数据结构体（简化版，用于对外接口）
 */



enum{
	order_stop = 0,				//0、停止动作
	order_run_front_check1,		//1、直行动作-顶升状态检查
	order_elevator_check,		//2、提升机检测
	order_run_front_check2,		//3、直行动作-定位状态检查
	order_run_front,			//4、直行动作
	order_run_front_zero,		//5、直行定位动作
	order_run_front_hand,		//6、手动动作
	order_jack,					//7、顶升动作
	order_no1,					//8、预留1 暂无动作
	order_run_Cross_check1,		//9、横行动作-顶升状态检查
	order_run_Cross_check2,		//10、横行动作-定位状态检查
	order_run_Cross,			//11、横行动作
	order_run_Cross_zero,		//12、横行定位动作
};
typedef struct
{
	unsigned char Bit0:1;
	unsigned char Bit1:1;
	unsigned char Bit2:1;
	unsigned char Bit3:1;
	unsigned char Bit4:1;
	unsigned char Bit5:1;
	unsigned char Bit6:1;
	unsigned char Bit7:1;
}strBit8;


typedef struct
{
	unsigned char run_begin;
	unsigned char run_mode;//设备运行模式 0：手动；1：自动；
	unsigned char sysState[8];
	unsigned char sysState_st;//简要状态信息
	unsigned char Err_state[48];//故障位图
	unsigned char debugbuf[10];
	unsigned char jack_pick_put;
	unsigned char err_total;
	unsigned char factorytest_mode;
	unsigned char web_location;
	unsigned char web_mode;

	unsigned char led_state;
	unsigned char TimeCnt;
	unsigned char CapLow;
	unsigned char run_all_map;

	// GD 控制变量
	unsigned char gd_relay;		// 固态继电器：0-不激活  1-激活
	unsigned char gd_buzzer;	// 蜂鸣器：0-关闭  1-响
	unsigned char gd_led;		// 灯带颜色：0-红 1-绿 2-蓝 3-黄紫 4-黄 5-青 6-白 7-黑


	unsigned short RunGoZeroTm;//行走定位时间监控
  	unsigned char run_endTm;//结束延时
	unsigned char P_count;
	unsigned char jack_timeout;
	unsigned char jack_delay;
	unsigned short HeartTm;

//-----------huade-rcs---------------//
	unsigned char	TP_sacn_point[8];
	unsigned char	TP_target_point[8];
	unsigned char	TP_start_id[3];			//当前或起点id
	unsigned char 	TP_end_id[3];			//当前要移动的id
	unsigned char 	taskNo;					//唯一标识任务
	unsigned char 	segNo;					//唯一标识
	unsigned char	heart_ack;				//心跳应答
	unsigned char 	taskResult;				//任务状态 0：任务执行成功；1：接收任务成功；2：接收到重复任务；其他错误编码
	unsigned char 	move_dir;				
	unsigned char	hasrack;				//是否带货  0--不带货  1--带货
	unsigned char 	zhuanwanban;			//是否转弯板 
	unsigned char 	HeartAck;
	unsigned char	pes_taskNo;				//PES通道独立任务号（与本地表单任务号隔离，防重复判重和陌生应答）
	unsigned char	pes_taskResult;			//PES通道独立任务结果
	unsigned char	pes_HeartAck;			//PES通道独立应答标志
	unsigned char	task_source;			//任务/轨迹来源 0:无 1:PES/WCS下发 2:车端自主
	unsigned char	trajectory_active;		//当前任务是否存在有效移动轨迹(起终点)
	float z_run_s_commd;
	float h_run_s_commd;
	float Zrun_s_commd_record;
	float Hrun_s_commd_record;
	unsigned char web_para_change;
//------------end---------------------//













	//--------LS_state---------//
	unsigned char jack_dir; //用于判断顶升当前所处位置 0重新上电  1底部  2中部  3顶部  4移动中 5
	unsigned char jack_location; //急停后网页闪烁显示当前位置
	unsigned char palletState;//托盘举升状态
	unsigned char reserveState; //换向状态
	unsigned char lowElectricFlag;
	
	unsigned char ElevatorDelay;
	unsigned char enable_state;
	unsigned char run_zero_t;	//找点动作的当前方向
	unsigned char run_zero_times;//找点方向切换延时	
	unsigned char can_sent_tm;
	unsigned int web_ctr_run_tm;
	unsigned char check_pallect_tm;
	unsigned char report_action_endTm;
	unsigned char location_scan_tim;
	unsigned char power;
	unsigned char first_into_location;
	unsigned char urgency_cnt;
	unsigned char report_action_end;
	unsigned char ctrol_follow;
	unsigned char obstacle_mode;
	unsigned char report_enble;
	unsigned char jack_break_tm;
	unsigned char palletSensorState; //取货时托盘光电状态  1-两个都触发  2-一个光电触发 3-都没触发
	unsigned char tcp_recreat_tm; //tcp创建失败后间隔一段时间再重新创建
	unsigned char WifiConnectFlag_cnt;
	unsigned char WifiConnectFlag;
	unsigned char WifiConnectTm;
	unsigned char run_motor_state; //行走电机使能状态
	unsigned char jack_motor_state;
	
	unsigned char runtestflag;
	
	unsigned short Last_SeqNum;
	unsigned int bound_rate;
    unsigned int jack_stop_tm;
	
	unsigned int lwip_pcb_addr;
	unsigned int lwip_pcb_size;	
	unsigned char first_power_on;

    unsigned short flash_check_sum;

    //取货时托盘自动调整
    unsigned char takeStep;
    float take_run_value;
    unsigned char take_stop_delay;
    unsigned char take_run_zero;
    unsigned char take_run_zero_time;
    unsigned short take_over_time;    //取货超时
    
    //零件类型和使用
    unsigned short componentType;
    unsigned int usage;

    //编码器自动调整
    float delt_runZ_s;          //直行编码器误差
    float post_Z_k;              //直行系数临时计算
    float post_Zk_sum;          //直行系数临时计算和
    unsigned char pos_k_Z_cnt;  //直行调整次数

    float delt_runH_s;          //横行编码器误差
    float post_H_k;             //横行系数临时计算
    float post_Hk_sum;          //横行系数临时计算和
    unsigned char pos_k_H_cnt;  //横行调整次数
    

    unsigned char motor_v_keep_time;
    unsigned char motor_s_keep_time;
    unsigned char scan_twice_flag; //定位完成未扫到码，再次扫码标志
    unsigned char start_id_check;

//	unsigned char obstacle_mode;
	unsigned char shukong_mode;

    unsigned char encode_adjust_flag;
    unsigned char encode_adjust_flagH;
    unsigned char loc_reverse_flag;
    unsigned char cnt_10ms;
    unsigned char jack_init_flag;
    float aad1;
    unsigned char aad1_cnt;
    unsigned char can_sent_cnt; 
	unsigned char finish_check_sensor;
	unsigned char front_camera_error;
	unsigned char back_camera_error;
	unsigned char left_camera_error;
	unsigned char right_camera_error;


}strramdata; 


extern strramdata RamData;

typedef struct
{
	unsigned char MakeTime[14];	//生产日期(F13F)
	unsigned short board_id;	//本机id
	unsigned char  ip_addr[4];	//本机ip
	unsigned short ip_port;		//本机端口号
	unsigned char ip_wifi[4];	//WiFi模块ip
  unsigned char TP_sacn_point[4]; //设置rfid码
	float speedS;	            //直行点动转速
	float Mileage;              //直行里程
	float HMileage;	            //横行里程
	unsigned long	flex_num;   //伸缩叉使用次数
	float lseekrec;	            //记录保存偏移量
	float pos_k;		        //编码器修正系数
	float pos_k_H;		        //编码器修正系数
	float flex_SD;	            //单伸距离 - 切直行电机旋转圈数
	float flex_DD;	            //双伸距离 - 切横行电机旋转圈数
	float flex_Up_DD;	        //提升机取货距离 --- 提升机检测
	float run_Vmax;				//直行最大速度
	float run_aa;				//直行加加速度
	float run_a1;				//直行加速度
	float run_a2;				//直行减速
	float runH_Vmax;			//横行最大速度
	float runH_aa;				//横行加加速度
	float runH_a1;				//横行加速度
	float runH_a2;				//横行减速度
	unsigned short flexTalarm;		//伸缩叉扭矩报警阈值
	unsigned short flexT;	    //伸缩叉扭矩监测
	float flex_s_omore;	        //回拉距离
	unsigned long runH_down;	//横行降沿
	unsigned char soft_var[8];  //软件版本号
	unsigned char hard_var[4];  //硬件版本号
	unsigned char mact_var[4];  //机械版本号

	unsigned long runZ_up;      //直行上沿
	unsigned long runZ_down;    //直行降沿

	float runZ_mix_adc;         //直行定位速度
	float runH_mix_adc;         //横行定位速度
	float runZ_s;               //直行二段速距离 --- 顶升电机找原点时的转速
	float runH_s;               //横行二段速距离 --- 顶升电机最大转速
	float runZ_k;               //直行脉冲修正系数
	float runH_k;               //横行脉冲修正系数
	float runZ_s0;              //直行提前减速距离 --- 提前减速位移
	float runH_s0;              //横行提前减速距离 --- 提前减速位移
	unsigned long runZ_keep;    //直行保持
//	unsigned long TCPlseekrec;	//记录保存偏移量
	float DvalueS;	            //直行位移容差值
	float DvalueC;	            //横行位移容差值
	unsigned long runH_keep;	//横行保持
	unsigned long runH_up;	    //横行上沿	
	float speedC;	            //横行点动转速
	unsigned char remoteip[4];	//远端服务器地址
	unsigned short udp_demo_port;		//定义udp连接的端口 ----主动上传的远端接口
	unsigned short udp_rev_port;		//接收的远端端口号	
	unsigned char TCP_UDP_type;	//TCP/UDP模式切换，0：tcp_server  1：udp  2:tcp_client
//	float lseekrec2;	        //记录保存偏移量
//	unsigned long cntarget_id;	//更新点	
	float flex_SD_put;	        //单伸放距离 --- 举起脉冲数

	unsigned char anti_collision;	//避障
	unsigned char crc;
	unsigned short end;				//参数结束 16H
	
	float flex_Up_put;              //提升机放货
    unsigned short ZCorrection_mode;//直行矫正      //unsigned short gotovalq_pu;     //取货空出
	unsigned short HCorrection_mode;//横行矫正      //unsigned short back_pu;	        //取货载货回
	unsigned short ZCollision_mode; //直行防撞      //unsigned short gotoval_pd;      //放货载货出
	unsigned short HCollision_mode; //横行防撞      //unsigned short backq_pd;	    //放货空回	
	int close_hole_location;        //关闭孔定位功能 ，全用定位板定位//float flex_QR_DD;	            //嵌入式料箱提升机	
	float flex_DD_put;	            //双伸放距离 
  unsigned short factorytest_mode;        //工厂测试
	float flex_s;
	//顶升距离
//	float jack_H; //横行位置
//	float jack_Z; //直行位置
//	float jack_J; //举起位置

    float  jiaozheng;
}strflashinfo;
extern strflashinfo FlashInfo;





//-------------------------------------系统运行状态---------------------------------------------------------//
#define Err_Flash									(((strBit8 *)(&RamData.sysState_st))->Bit0)	//穿梭车发生故障
#define Err_power									(((strBit8 *)(&RamData.sysState_st))->Bit1)	//电源检测模块通信状态 、电量低
#define Flash_ready									(((strBit8 *)(&RamData.sysState_st))->Bit2)	//穿梭车就绪
#define flash_working								(((strBit8 *)(&RamData.sysState_st))->Bit3)	//穿梭车正在执行指令
#define flash_not_ready								(((strBit8 *)(&RamData.sysState_st))->Bit4)	//未就绪
#define flash_check									(((strBit8 *)(&RamData.sysState_st))->Bit5)	//自校准中
#define Err_sdcard									(((strBit8 *)(&RamData.sysState_st))->Bit6)	//sd卡异常
#define Ex_power									(((strBit8 *)(&RamData.sysState_st))->Bit7)	//在充电桩位置




//-------------------------------------系统运行状态详细---------------------------------------------------------//
#define Err_movestop						(((strBit8 *)(&RamData.Err_state[0]))->Bit0)	//1、急停被激活
#define Err_MotoAct							(((strBit8 *)(&RamData.Err_state[0]))->Bit1)	//2、电机未激活
#define Err_power_low						(((strBit8 *)(&RamData.Err_state[0]))->Bit2)	//3、电压低报警
#define Err_Scoder							(((strBit8 *)(&RamData.Err_state[0]))->Bit3)	//4、直行编码器误差大
#define Err_Ccoder					     	(((strBit8 *)(&RamData.Err_state[0]))->Bit4)	//5、横行编码器误差大
#define Err_driveZ        					(((strBit8 *)(&RamData.Err_state[0]))->Bit5)	//6、伺服直行驱动器报警
#define Err_driveH        					(((strBit8 *)(&RamData.Err_state[0]))->Bit6)	//7、伺服横行驱动器报警
#define Err_driveJ        					(((strBit8 *)(&RamData.Err_state[0]))->Bit7)	//8、伺服顶升驱动器报警

#define Err_Dingwei							(((strBit8 *)(&RamData.Err_state[1]))->Bit0)	//9、直行定位，未检测到定位点
#define Err_HDingwei						(((strBit8 *)(&RamData.Err_state[1]))->Bit1)	//10、横行定位，未检测到定位点
#define Err_Dingweiovertm					(((strBit8 *)(&RamData.Err_state[1]))->Bit2)	//11、定位超时
#define Err_location	    				(((strBit8 *)(&RamData.Err_state[1]))->Bit3)	//12、定位未开启
#define Err_scan	        				(((strBit8 *)(&RamData.Err_state[1]))->Bit4)	//13、扫码失败
#define Err_obstacle_Z						(((strBit8 *)(&RamData.Err_state[1]))->Bit5)	//14、直行巷道有障碍物
#define Err_obstacle_H						(((strBit8 *)(&RamData.Err_state[1]))->Bit6)	//15、横行巷道有障碍物
#define Err_takerack						(((strBit8 *)(&RamData.Err_state[1]))->Bit7)    //16、取货时托盘未居中

#define Err_jackOver						(((strBit8 *)(&RamData.Err_state[2]))->Bit0) 	//17
#define Err_sync							(((strBit8 *)(&RamData.Err_state[2]))->Bit1) 	//18
#define Err_rackFalling						(((strBit8 *)(&RamData.Err_state[2]))->Bit2)	//19、托盘倾斜或掉落
#define Err_orderformat						(((strBit8 *)(&RamData.Err_state[2]))->Bit3)	//20、指令格式错误
#define Err_commZ         					(((strBit8 *)(&RamData.Err_state[2]))->Bit4)	//21、伺服直行驱动器通信中断
#define Err_NoElevator						(((strBit8 *)(&RamData.Err_state[2]))->Bit5)	//22、未检测到提升机
#define Err_bat_comm_timeout                (((strBit8 *)(&RamData.Err_state[2]))->Bit6)   	//23、电池通讯超时
#define Err_scan_comm_timeout               (((strBit8 *)(&RamData.Err_state[2]))->Bit7)   	//24、扫码通讯超时

#define Err_radar_comm_timeout              (((strBit8 *)(&RamData.Err_state[3]))->Bit0)   	//25、雷达通讯超时
#define Err_jack_init						(((strBit8 *)(&RamData.Err_state[3]))->Bit1)   	//26、举升未初始化
#define Err_Othererr						(((strBit8 *)(&RamData.Err_state[3]))->Bit2) 	//27、其它错误
#define Err_wlan							(((strBit8 *)(&RamData.Err_state[3]))->Bit3)	//28、网络状态异常
#define Err_Flash_id						(((strBit8 *)(&RamData.Err_state[3]))->Bit4)	//29、穿梭车编号错误
#define Err_run_maintain					(((strBit8 *)(&RamData.Err_state[3]))->Bit5)	//30、直行轮需要保养
#define Err_flex_maintain					(((strBit8 *)(&RamData.Err_state[3]))->Bit6)	//31、顶升需要保养
#define Err_commH         					(((strBit8 *)(&RamData.Err_state[3]))->Bit7)	//32、伺服横行驱动器通信中断

#define Err_commJ         					(((strBit8 *)(&RamData.Err_state[4]))->Bit0)	//33、伺服顶升驱动器通信中断
#define Err_jackdown	    				(((strBit8 *)(&RamData.Err_state[4]))->Bit1)	//34、顶升下到位失败
#define Err_jackup	      					(((strBit8 *)(&RamData.Err_state[4]))->Bit2)	//35、顶升上到位失败
#define Err_IO_comm_timeout                 (((strBit8 *)(&RamData.Err_state[4]))->Bit3)   	//36、IO通讯超时



unsigned char StrCmp(const unsigned char *buf,const unsigned char *buf2, unsigned char Lth) ;
void CopyRam(unsigned char *str,unsigned char *dst,unsigned short len);
void RevCopyRam(unsigned char *str,unsigned char *dst,unsigned short len);
void ClrRam(unsigned char *str,unsigned short len);


extern pthread_mutex_t RamData_mutex;
extern unsigned char Alarm_state ;
extern can_data_t          	g_can_data;
extern IO_rec_data_t        g_IO;
extern distance_data_t      g_distance_data;
extern WebFlag              g_web_data;
extern scan_data_t          g_scan_data;
extern Battery_t            g_battery_data;




#endif