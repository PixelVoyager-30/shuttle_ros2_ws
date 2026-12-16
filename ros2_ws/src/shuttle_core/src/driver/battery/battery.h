#ifndef _BATTERY_H
#define _BATTERY_H

#define BATTYPE             1           //电池类型 0-派力电池   1-容能电池  2-润能电池
#define ADDING_CYCLE_TIME   1           //1通信协议增加充放电循环次数

#define EXPORT_35AH_BAT     0           //出口35AH电池

#ifndef BAT485ADDR
#define BAT485ADDR          0x01        //电池485从机地址
#endif

// 电池串口设备 4851通道，波特率9600
#define SERIAL_4851_DEV  "/dev/ttyS1"

typedef struct
{
	unsigned char tx_buf[15];
	unsigned char rx_buf[70];
	unsigned char rx_len;
	unsigned char tx_len;
    unsigned char rx_state;
	unsigned char rx_success;           //接收成功后切换波特率至115200给RFID用
	short max_temp;
	short min_temp;
	unsigned char state;                //冲放电状态 0：静止  1：充电  2：放电
    unsigned char info_type;            //电池信息类型 1:电压电量  2:温度  3:充放电状态
    unsigned char ask_times;  	        //查询次数，用于通讯超时
    unsigned char polling_step;         //轮询查询标志,派力轮询电压电量、温度、充放电状态时用
	unsigned short percentage;
	unsigned short time;
	short current;	
	unsigned int voltage;
	unsigned int cycle_times;           //充电次数
    unsigned short cell_voltage[16];     //电芯电压
    unsigned short cell_max_v_difference;  //电芯最大压差
    
    unsigned char sent_tm;              //发送等待超时计数(派力电池用)
    unsigned char commu_times;          //通讯次数计数(派力电池用)
    unsigned char commu_times_cnt;      //通讯超时计数(派力电池用)
    unsigned char commu_timeout;        //485通讯超时标志 0-正常 1-超时
}Battery_t;
extern Battery_t battery;
extern int battery_serial_fd;

/**
*********************************
* @brief    电池电压电量、温度、充放电状态等信息查询
* @param
* @return
*********************************
*/
void battery_read_data(void);

/**
*********************************
* @brief    电池数据接收(读取串口数据并分发给协议接收函数)
* @param
* @return
*********************************
*/
void battery_receive_usart_data(void);

/**
*********************************
* @brief    电池数据解析
* @param
* @return
*********************************
*/
void battery_handle_received_data(void);


int Battery_Init(void);
int Battery_Close(void);
void Get_Battery_Data(Battery_t *data);
void Clear_Battery_Data(void);

#endif
