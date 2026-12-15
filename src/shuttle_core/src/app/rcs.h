#ifndef _RCS_H
#define _RCS_H


//#define RCS
#define Run_Z_F		1
#define Run_Z_B		2
#define Run_H_L		3
#define Run_H_R		4

//---------------------------托盘穿梭车------------------------//
#pragma pack (1) /*指定按2字节对齐*/
typedef struct{
	unsigned short 	firstFrame;						//数据头
	unsigned short 	length;							//数据长度
	unsigned char 	seqNo;							//报文唯一标识
	unsigned char 	deviveType;						//设备类型  1：穿梭板（华德）
	unsigned char	deviceNo;						//唯一标识设备号
	unsigned char 	taskNo;							//唯一标识任务
	unsigned char 	taskType;						//任务类型  1：x正向；2x反向；3y正向；4y反向；5顶升托盘；6放下托盘；7设置坐标；8解除管制
	unsigned int 	distance;						//运动距离?????????????上限63m
	unsigned char	start_point[3];					//起始点
	unsigned char	end_point[3];					//终点
	unsigned char	hasrack;						//是否带货  0--不带货  1--带货
	unsigned char 	zhuanwanban;
	unsigned short	crc16;							//校验
	unsigned char 	endFrame[2];					//数据头
}HDRecMod;//接受WCS指令结构--穿梭板协议

typedef struct{
	unsigned short 	firstFrame;						//数据头
	unsigned char 	length[2];						//数据长度 length[0]<<8|length[1]
	unsigned char 	seqNo;							//报文唯一标识
	unsigned char 	deviveType;						//设备类型  1：穿梭板（华德）
	unsigned char	deviceNo;						//唯一标识设备号
	unsigned char 	taskNo;							//唯一标识任务
	unsigned char 	taskResult;						//任务类型  1：x正向；2x反向；3y正向；4y反向；5顶升托盘；6放下托盘；7设置坐标；8解除管制
	unsigned char	start_point[3];					//起始点
	unsigned char	distance[4];					//行走之后走的距离
	unsigned char	curBarcode[4];
	unsigned char 	carState;						//小车状态，1就绪；2任务中；3充电中；4管制；5异常
	unsigned char 	palletState;					//0托板降状态；1托板升状态；2异常状态
	unsigned char 	reserveState;					//0x13巷道；0x24坡道
	unsigned char 	moveDir;						//行走方向，0静止中；1~4
	unsigned char	hasrack;						//是否带货  0--不带货  1--带货
	unsigned char 	electric;						//电池电量
	unsigned char 	error[15];						//错误字
#ifndef RCS    
	unsigned short 	componentType;					//零件类型
	unsigned int 	usage;							//使用情况
#else    
	unsigned char 	Reserve3[4];					//预留
#endif
	unsigned short 	crc16;							//校验
	unsigned short 	endFrame;						//数据头
}HDCMDACK;//RCS-动作指令应答




#pragma pack () /*取消指定对齐，恢复缺省对齐*/




unsigned char Rcs_shuttle(unsigned char *buf, int len);
unsigned char Rcs_shuttle_with_source(unsigned char *buf, int len, unsigned char task_source);
void RCS_huade_ack(void);


#endif
