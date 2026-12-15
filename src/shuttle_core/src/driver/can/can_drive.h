#ifndef _CAN_DRIVE_H
#define _CAN_DRIVE_H

#include <stdio.h>
#include <sys/types.h>
#include <linux/can.h>   // 包含CAN帧结构定义
#include <pthread.h>     // 读写锁相关

#define BUF_SIZE 255  // 缓冲区大小宏定义

// #define RUJing_pulse	 131072.0f
#define RUJing_pulse	 10000.0f  //调整和雷赛一样。10000个脉冲一圈


typedef union
{
	unsigned char buf[4];
	int s;
}can_union_t;

typedef struct
{
	unsigned char Zruncomm; //通信中断标志
	unsigned char Hruncomm;
	unsigned char Jackcomm;
	unsigned char Zrunenable;
	unsigned char Hrunenable;
	unsigned char Jackenable;
	unsigned char Enableflag;
	unsigned char ReachPosition;//目标位置到
	unsigned char JackReachPosition;
	unsigned short ZrunT;
	unsigned short CrunT;
	unsigned short Zrunalarm;
	unsigned short Jackalarm;
	short ZrunV;
	short HrunV;
	short JackV;
	float Zrun;
	float Hrun;
	float Jack;
}can_data_t;


typedef struct
{
	unsigned char buf[8];
	unsigned char flag;
}can_send_t;








extern can_union_t CAN_runZ_Data;
extern can_union_t CAN_runH_Data;
extern can_union_t CAN_jack_Data;
extern can_union_t CAN_runT;
extern can_union_t Location;

extern can_data_t CANS;
extern can_data_t g_can_data;  // 全局CAN数据

// CAN数据读写锁声明
extern pthread_rwlock_t can_rwlock;





//#define CAN_run_KZ  57.5958  //165*3.1415926 /9






unsigned char Can0_Send_Msg(int id, unsigned char* msg, unsigned char len);
unsigned char Can1_Send_Msg(int fd, int id, unsigned char* msg, unsigned char len);
/**
 * @brief CAN发送数据函数（通用，支持任意CAN接口）
 * @param fd - CAN socket文件描述符
 * @param id - 目标设备的CAN ID
 * @param msg - 待发送的数据数组（最大8字节，符合CAN标准帧格式）
 * @param len - 发送数据的长度（1-8字节）
 * @return 0-发送成功，1-发送失败
 */
unsigned char Can_Send_Msg(int fd, int id, unsigned char* msg, unsigned char len);



/**
 * @brief 初始化CAN总线
 * @param chose_init_can 0-初始化CAN0，1-初始化CAN1，2-初始化CAN0和CAN1
 * @return 0-初始化成功，-1-初始化失败
 */
int Can_Init(char chose_init_can);

/**
 * @brief 关闭CAN0和CAN1并释放资源
 *
 * 该函数会关闭socket文件描述符、关闭CAN网络接口，
 * 并销毁读写锁。
 */
void Can_Close(void);


/**
 * @brief 获取CAN数据
 * @param data - 输出参数，用于存储CAN数据
 * @return 0-成功，-1-失败
 */
int Get_Can_Data(can_data_t *data);

#endif  // CAN_H