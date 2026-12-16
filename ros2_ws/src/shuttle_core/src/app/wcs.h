#ifndef _WCS_H_
#define _WCS_H_

enum {
	_SAFE_NONE_ = 0,					//无须验证
	_SAFE_FAC_ = 1,						//工厂密码
	_SAFE_USER_ = 2,							//02级密码
	_SAFE_ROL_ = 0x80					//只读数据
};
typedef struct{
	unsigned char cmd;
	unsigned char len;
	unsigned char rec;
	unsigned char *pData;
	unsigned char WorR;
	unsigned char safe;
}strWR_Data;

typedef struct{
	unsigned char RxBuf[40];
	unsigned char ackbuf[74];
	unsigned char TxBuf[60];
	unsigned char TxLen;								//要发送的数据长度
	unsigned char ackLen;								//要发送的数据长度
	unsigned char RxCnt;
	unsigned char RxOk;
	unsigned char TxOk;
	unsigned char Sequential[2];					//穿梭车编号
	unsigned char Flash_id[2];				//序号
	unsigned char Command[2];						//命令					DR：行走；PU：取货；PD：放货；ST:状态简短信息；SD：状态详细信息
  unsigned char webmode;	    //1自动，2手动
	unsigned char ST_Sequential[2];					//st_sd的指令编号
	unsigned char Action_Sequential[2];					//st_sd的指令编号
	unsigned char Action_Command[2];					//st_sd的指令编号
	unsigned char ActionSide;						//取放货方向		3：单伸位-右侧；4：单伸位-左侧；30：双伸位-右侧；40：双伸位-左侧	
	unsigned char Distance[4];					//距离
}strWCS; 
extern strWCS WcsTrx;

typedef struct{
	unsigned char Sequential[2];				//序号
	unsigned char Flash_id[2];					//穿梭车编号
	unsigned char Command[2];						//命令					DR：行走；PU：取货；PD：放货；ST:状态简短信息；SD：状态详细信息
	unsigned char DestingType;				//终止位置类型	1:转向板；2、3、5：充电确认；4：货位
	unsigned char DestinationType[4];		//终止位置标志	接收WCS的条形码；
	unsigned char Direction;						//方向					1：向前；2；向后；3：向左；4：向右
	unsigned char Distance[4];					//距离
	unsigned char Speed[4];							//速度
	unsigned char ActionSide;						//取放货方向		3：单伸位-右侧；4：单伸位-左侧；30：双伸位-右侧；40：双伸位-左侧
	unsigned char Crc16[2];							//校验
	
}v4RecMod;//接受WCS指令结构

typedef struct{
	unsigned char Sequential[2];				//序号
	unsigned char Flash_id[2];					//穿梭车编号
	unsigned char Command[2];						//命令					01：行走；02：横行； 3：取货；4：放货；
	unsigned char Reserve1[2];					//预留1
	unsigned char Reserve2[4];					//预留2
	unsigned char Run_Z_Distance[8];		//直行距离
	unsigned char Run_H_Distance[8];		//横行距离
	unsigned char Reserve3[4];					//预留3
	unsigned char ActionSide[2];				//取放货方向		取货：2、6：单伸位-右侧；1、5：单伸位-左侧；8：双伸位-右侧；7：双伸位-左侧
																			//							放货：3、放货-左；4、放货-右；9：双伸放货-左；10：双伸-右				
	unsigned char Crc16[2];							//校验
}WHRecMod;//接受WCS指令结构

typedef struct{
	unsigned char Sequential[2];				//序号
	unsigned char Flash_id[2];					//穿梭车编号
	unsigned char Command[2];						//命令					DR：行走；PU：取货；PD：放货；ST:状态简短信息；SD：状态详细信息
	unsigned char Order_state[2];						//	应答或报错
	unsigned char Err_num[2];							//应答时 0，报错是为错误码
}WHSendMod;//接受WCS指令结构

typedef struct
{
	unsigned char rtc[6];					//时间
	unsigned char sequential[2];	//序号
	unsigned char type;					//通信类型
	unsigned char cmd[2];					//功能码
	unsigned char uartbuf[40];				//报文内容
	unsigned char r_n[1];					//换行
}strWcsRecord;//通信记录存储结构


// x正值 1----横行正值
// x反向	2----横行负值
// y正向	3----直行正值
// y反向	4----直行负值
//#define Run_Z_F		1
//#define Run_Z_B		2
//#define Run_H_L		3
//#define Run_H_R		4

#define Run_Z_F		1 //后
#define Run_Z_B		2 //前
#define Run_H_L		3
#define Run_H_R		4
//---------------------------end--------------------------//
void WCS_TCP(void);
void WCS_Write(unsigned char cmd);
void WCS_Read(unsigned char cmd);
void WCS_Send(unsigned char *buf,unsigned char len);
void WCS_Ack(unsigned char type);
void WCS_SendFE(void);
void WCS_report(unsigned char type);
unsigned char up_wcsrecord(unsigned char *buf,unsigned char type,unsigned char len);
// unsigned char read_wcsrecord(unsigned char *buf,unsigned char lastnum);
// void Wcs_Test_Report(void);
 void WCS_report_err(unsigned char mode);
// void Report_Rec(void);
// void WCS_report_st(unsigned char mode);
// unsigned char up_JXrecord(unsigned char *udp_revbuf);
// unsigned char testrecord(void);
// //void GetPostion_NUM(unsigned char *buf,unsigned char *pp);
// //void GetNUM_Postion(unsigned char *buf,unsigned char type);
// unsigned char WCS_Cainiao(void);
// void WCS_cainiao_ack(unsigned char mode,unsigned char actionEvent);
// unsigned char up_CNrevrecord(unsigned char *buf,unsigned short len);
// unsigned char up_CNrecord(unsigned char *buf);
// void err_msg(unsigned char* errbuf,unsigned char* sendbuf,unsigned char len);


void RTC_reset_lseekrec(void);

#endif
