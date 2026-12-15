#include "battery.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <termios.h>
#include <time.h>
#include <pthread.h>
#include <sys/select.h>

#include "../../common/log.h"


#define BAUDRATE             B9600      //波特率9600
#define SERIAL_TIMEOUT_US    100000      //串口单字节读取超时(100ms)
#define BAT_SEND_INTERVAL_US 500000     //电池查询周期(500ms)
#define BAT_COMM_TIMEOUT_S   30         //485通讯超时判定(30s)

Battery_t battery;
int battery_serial_fd = -1;

/* 线程句柄与运行标志 */
static pthread_t battery_recv_thread_id = 0;
static pthread_t battery_send_thread_id = 0;
static volatile int battery_recv_thread_running = 0;
static volatile int battery_send_thread_running = 0;

// 互斥锁
pthread_mutex_t Battery_mutex;
static volatile int battery_mutex_initialized = 0;

/* 最后收到有效数据的时间(用于通讯超时判断) */
static time_t last_valid_recv_time = 0;



/**
 * @brief 配置串口参数 9600 8N1, 原始模式
 */
static int configure_serial(int fd)
{
    struct termios options;

    if (fd < 0) {
        return -1;
    }

    if (tcgetattr(fd, &options) != 0) {
        perror("battery.c: configure_serial - tcgetattr failed");
        return -1;
    }

    /* 波特率 9600 */
    cfsetispeed(&options, BAUDRATE);
    cfsetospeed(&options, BAUDRATE);

    /* 数据位8, 无校验, 1停止位 */
    options.c_cflag &= ~PARENB;
    options.c_cflag &= ~CSTOPB;
    options.c_cflag &= ~CSIZE;
    options.c_cflag |= CS8;
    /* 使能接收, 本地连接 */
    options.c_cflag |= (CREAD | CLOCAL);
    /* 关闭硬件流控 */
    options.c_cflag &= ~CRTSCTS;

    /* 原始模式: 关闭行处理/回显/信号 */
    options.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
    /* 关闭输出处理 */
    options.c_oflag &= ~(OPOST | ONLCR | OCRNL | ONOCR | ONLRET);
    /* 关闭软件流控/输入映射 */
    options.c_iflag &= ~(IXON | IXOFF | IXANY | ICRNL | INLCR | IGNCR);

    /* 非阻塞读取(配合select使用) */
    options.c_cc[VMIN] = 0;
    options.c_cc[VTIME] = 0;

    tcflush(fd, TCIOFLUSH);
    if (tcsetattr(fd, TCSANOW, &options) != 0) {
        perror("battery.c: configure_serial - tcsetattr failed");
        return -1;
    }

    LOG_INFO("battery.c: serial port configured (9600 8N1)\n");
    return 0;
}

/**
 * @brief 打开电池串口设备
 */
static int open_battery_serial(void)
{
    int fd;

    fd = open(SERIAL_4851_DEV, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        LOG_ERROR("battery.c: open %s failed: %s\n", SERIAL_4851_DEV, strerror(errno));
        return -1;
    }

    if (configure_serial(fd) != 0) {
        close(fd);
        return -1;
    }

    battery_serial_fd = fd;
    LOG_INFO("battery.c: open %s success, fd=%d\n", SERIAL_4851_DEV, fd);
    return 0;
}

/**
 * @brief 关闭电池串口设备
 */
static void close_battery_serial(void)
{
    if (battery_serial_fd >= 0) {
        close(battery_serial_fd);
        battery_serial_fd = -1;
    }
}

/**
 * @brief 串口发送数据
 */
static int battery_serial_send(unsigned char *buf, int len)
{
    ssize_t ret;

    if (battery_serial_fd < 0) {
        LOG_ERROR("battery.c: serial send failed, fd not open\n");
        return -1;
    }
    if (buf == NULL || len <= 0) {
        return -1;
    }

    ret = write(battery_serial_fd, buf, (size_t)len);
    if (ret < 0) {
        perror("battery.c: serial write failed");
        return -1;
    }
    /* 等待发送缓冲区排空 */
    tcdrain(battery_serial_fd);

    return (int)ret;
}

/**
 * @brief 串口接收单字节
 * @return 1-收到数据  0-超时无数据  -1-错误
 */
static int battery_serial_receive_byte(unsigned char *data)
{
    fd_set read_fds;
    struct timeval timeout;
    ssize_t ret;

    if (battery_serial_fd < 0 || data == NULL) {
        return -1;
    }

    FD_ZERO(&read_fds);
    FD_SET(battery_serial_fd, &read_fds);
    timeout.tv_sec = 0;
    timeout.tv_usec = SERIAL_TIMEOUT_US;

    ret = select(battery_serial_fd + 1, &read_fds, NULL, NULL, &timeout);
    if (ret < 0) {
        perror("battery.c: select failed");
        return -1;
    } else if (ret == 0) {
        return 0;   //超时
    }

    ret = read(battery_serial_fd, data, 1);
    if (ret < 0) {
        perror("battery.c: serial read failed");
        return -1;
    }
    return (int)ret;
}

/* ============================================================
 * 互斥锁
 * ============================================================ */
static int init_battery_mutex(void)
{
    if (battery_mutex_initialized) {
        return 0;
    }
    if (pthread_mutex_init(&Battery_mutex, NULL) != 0) {
        perror("battery.c: init_battery_mutex - Failed to init mutex");
        return -1;
    }
    battery_mutex_initialized = 1;
    LOG_INFO("battery.c: Battery mutex initialized successfully\n");
    return 0;
}

static int destroy_battery_mutex(void)
{
    if (!battery_mutex_initialized) {
        return -1;
    }
    if (pthread_mutex_destroy(&Battery_mutex) != 0) {
        perror("battery.c: destroy_battery_mutex - Failed to destroy mutex");
        return -1;
    }
    battery_mutex_initialized = 0;
    LOG_INFO("battery.c: Battery mutex destroyed successfully\n");
    return 0;
}

/* ============================================================
 * 电池协议
 * ============================================================ */
#if BATTYPE == 0    //派力电池
/********************************派力电池****************************************/
//和校验
static unsigned char check_of_sum(unsigned char *Buf,unsigned char Len)
{
  unsigned char i =0;
  unsigned char sum =0;
  unsigned char checksum =0;
  
  for(i=0; i<Len; i++)
  {
    sum += *Buf++;
  }
  checksum = sum & 0xff;
  return checksum;
}

//派力查询电压电量
static void PL_battery_percentage_inquire(void)
{
	battery.tx_buf[0] = 0xa5;
	battery.tx_buf[1] = 0x40;
	battery.tx_buf[2] = 0x90;
	battery.tx_buf[3] = 0x08;
	battery.tx_buf[4] = 0x00;
	battery.tx_buf[5] = 0x00;
	battery.tx_buf[6] = 0x00;
	battery.tx_buf[7] = 0x00;
	battery.tx_buf[8] = 0x00;
	battery.tx_buf[9] = 0x00;
	battery.tx_buf[10] = 0x00;
	battery.tx_buf[11] = 0x00;
	battery.tx_buf[12] = 0x7d;

	if(battery_serial_send(battery.tx_buf, 13) < 0)
	{
		LOG_ERROR("battery.c: PL battery percentage inquire send failed\n");
	}
}

//派力查询充放电状态
static void PL_battery_state_inquire(void)
{
	battery.tx_len = 0;
	battery.tx_buf[battery.tx_len++] = 0xa5;
	battery.tx_buf[battery.tx_len++] = 0x40;
	battery.tx_buf[battery.tx_len++] = 0x93;
	battery.tx_buf[battery.tx_len++] = 0x08;
	battery.tx_buf[battery.tx_len++] = 0x00;
	battery.tx_buf[battery.tx_len++] = 0x00;
	battery.tx_buf[battery.tx_len++] = 0x00;
	battery.tx_buf[battery.tx_len++] = 0x00;
	battery.tx_buf[battery.tx_len++] = 0x00;
	battery.tx_buf[battery.tx_len++] = 0x00;
	battery.tx_buf[battery.tx_len++] = 0x00;
	battery.tx_buf[battery.tx_len++] = 0x00;
	battery.tx_buf[battery.tx_len++] = 0x80;

	if(battery_serial_send(battery.tx_buf, battery.tx_len) < 0)
	{
		LOG_ERROR("battery.c: PL battery state inquire send failed\n");
	}
}

//查询电池温度
static void PL_battery_tmp_inquire(void)
{
	battery.tx_len = 0;
	battery.tx_buf[battery.tx_len++] = 0xa5;
	battery.tx_buf[battery.tx_len++] = 0x40;
	battery.tx_buf[battery.tx_len++] = 0x92;
	battery.tx_buf[battery.tx_len++] = 0x08;
	battery.tx_buf[battery.tx_len++] = 0x00;
	battery.tx_buf[battery.tx_len++] = 0x00;
	battery.tx_buf[battery.tx_len++] = 0x00;
	battery.tx_buf[battery.tx_len++] = 0x00;
	battery.tx_buf[battery.tx_len++] = 0x00;
	battery.tx_buf[battery.tx_len++] = 0x00;
	battery.tx_buf[battery.tx_len++] = 0x00;
	battery.tx_buf[battery.tx_len++] = 0x00;
	battery.tx_buf[battery.tx_len++] = 0x7f;

	if(battery_serial_send(battery.tx_buf, battery.tx_len) < 0)
	{
		LOG_ERROR("battery.c: PL battery tmp inquire send failed\n");
	}
}

/**
*********************************
* @brief    接收存储电池数据
* @param    addr:电池485通讯地址
* @param    data:数据 
* @return
*********************************
*/
static void PL_bat_data_receive(unsigned char addr, unsigned char data)
{
	if(battery.rx_len > 12) battery.rx_len = 0; //防止溢出
	
    
    switch (battery.rx_len) 
    {
        case 0: //头帧
            if(data != 0xA5) return;
            break;
        case 1: //地址
            if(data != addr) 
            {
                battery.rx_len = 0;
                return;
            }           
            break;
        case 2: //数据ID
            if((data != 0x90) && (data != 0x92) && (data != 0x93) ) 
            {
                battery.rx_len = 0;
                return;
            }  
            break;
        case 3: //数据长度固定为8
            if(data != 0x08) 
            {
                battery.rx_len = 0;
                return;
            }             
            break;
            
        default:
            break;   
    }   
	
	battery.rx_buf[battery.rx_len++] = data;
	
	switch(battery.rx_len)
	{
		case 1:
			if(battery.rx_buf[0] != 0xA5) battery.rx_len = 0;
			break;
		case 2:
			if(battery.rx_buf[1] != addr) battery.rx_len = 0;
			break;
		case 3:
			if((battery.rx_buf[2] != 0x90) && (battery.rx_buf[2] != 0x92) && (battery.rx_buf[2] != 0x93) ) 
            {
                battery.rx_len = 0;
            }
			break;
        case 4:
            if(battery.rx_buf[3] != 0x08) battery.rx_len = 0;
            break;
		case 12: //接收完成
			battery.rx_state = 1;
			battery.rx_len = 0;
            battery.commu_times_cnt = 0;
			break;
		default:
			break;
	
	}

}


/**
*********************************
* @brief    电池数据解析
* @param    
* @return
*********************************
*/
static void PL_bat_info_analyze(void)
{
    unsigned char PL_sum_check = 0;
	if(!battery.rx_state) //接收未完成
	{
		return;
	}
	battery.rx_state = 0;
    
    PL_sum_check = check_of_sum(battery.rx_buf,12);
    if(PL_sum_check != battery.rx_buf[12]) //校验和
    {
        return;
    }

    battery.commu_times_cnt = 0;
    switch(battery.rx_buf[2])
    {
        case 0x90:
            battery.voltage = (battery.rx_buf[4] << 8 | battery.rx_buf[5]); //电压 499---49.9V           
            battery.percentage = ((battery.rx_buf[10]<<8 | battery.rx_buf[11])) ; //电池电量百分比 例：985---电池电量98.5%  
            battery.info_type = 0;
            break;	
        
        case 0x92:
            battery.max_temp = battery.rx_buf[4] - 40; //单体最高温度,40摄氏度偏移
            battery.min_temp = battery.rx_buf[6] - 40; //单体最低温度	
            battery.info_type = 1;        
            break;
        
        case 0x93:
            battery.state = battery.rx_buf[4]; // 0：静止  1：充电  2：放电	
            battery.info_type = 2;
            break;
            
        default:
            break;
        
    }    

}
/*********************************************************************************/
#elif BATTYPE == 1  //容能电池

//crc校验
static unsigned int CRC16_MB(unsigned char *cBuffer, unsigned int iBufLen)
{
    unsigned int i, j;  
	unsigned int wPolynom = 0xa001;
	unsigned int wCrc	  =	0xffff;
    for (i = 0; i < iBufLen; i++)
    {
        wCrc ^= cBuffer[i];
        for (j = 0; j < 8; j++)
        {
            if (wCrc &0x0001)
            {
                wCrc = (wCrc >> 1) ^ wPolynom;
            }
            else
            {
                wCrc = wCrc >> 1;
            }
        }
    }
    return wCrc;
}

static void RongN_bat_read_data(unsigned char addr)
{
	unsigned int crc16;
	battery.tx_len = 0;
    
#if EXPORT_35AH_BAT == 1 //出口电池
    
	battery.tx_buf[battery.tx_len++] = addr;
	battery.tx_buf[battery.tx_len++] = 0x03; 
	battery.tx_buf[battery.tx_len++] = 0x00;
	battery.tx_buf[battery.tx_len++] = 0x12; //18
	battery.tx_buf[battery.tx_len++] = 0x00;
	battery.tx_buf[battery.tx_len++] = 0x1b; //27
	crc16 = CRC16_MB(battery.tx_buf,6);
	battery.tx_buf[battery.tx_len++] = (crc16&0xFF); //低8位
	battery.tx_buf[battery.tx_len++] = (crc16&0xFF00)>>8; //高8位    
    
#else    
    
#if  ADDING_CYCLE_TIME == 0 
    
	battery.tx_buf[battery.tx_len++] = addr;
	battery.tx_buf[battery.tx_len++] = 0x03; 
	battery.tx_buf[battery.tx_len++] = 0x00;
	battery.tx_buf[battery.tx_len++] = 0x01;
	battery.tx_buf[battery.tx_len++] = 0x00;
	battery.tx_buf[battery.tx_len++] = 0x1B;
	crc16 = CRC16_MB(battery.tx_buf,6);
	battery.tx_buf[battery.tx_len++] = (crc16&0xFF); //低8位
	battery.tx_buf[battery.tx_len++] = (crc16&0xFF00)>>8; //高8位    

#else
    
	battery.tx_buf[battery.tx_len++] = addr;
	battery.tx_buf[battery.tx_len++] = 0x03; 
	battery.tx_buf[battery.tx_len++] = 0x00;
	battery.tx_buf[battery.tx_len++] = 0x01;
	battery.tx_buf[battery.tx_len++] = 0x00;
	battery.tx_buf[battery.tx_len++] = 0x1F;
	crc16 = CRC16_MB(battery.tx_buf,6);
	battery.tx_buf[battery.tx_len++] = (crc16&0xFF); //低8位
	battery.tx_buf[battery.tx_len++] = (crc16&0xFF00)>>8; //高8位    
    
#endif	//ADDING_CYCLE_TIME

#endif //EXPORT_35AH_BAT  
    
	if(battery_serial_send(battery.tx_buf, battery.tx_len) < 0)
	{
		LOG_ERROR("battery.c: RongN bat read data send failed\n");
	}
	battery.ask_times++;
}


/**
*********************************
* @brief    电池数据接收
* @param    addr:电池485通讯地址
* @param    data:数据 
* @return
*********************************
*/



static void RongN_bat_receive_usart_data(unsigned char addr, unsigned char data)
{ 
#if EXPORT_35AH_BAT == 1
    
	if(battery.rx_len > 58) battery.rx_len = 0;

	battery.rx_buf[battery.rx_len++] = data;
	
	switch(battery.rx_len)
	{
		case 1:
			if(battery.rx_buf[0] != addr) battery.rx_len = 0;
			break;
		case 2:
			if(battery.rx_buf[1] != 0x03) battery.rx_len = 0;
			break;
		case 3:
			if(battery.rx_buf[2] != 0x36) battery.rx_len = 0;
			break;
		case 59:
			battery.rx_state = 1;
			battery.rx_len = 0;
            battery.ask_times = 0;
			battery.rx_success = 1;
			break;
		default:
			break;
	
	}    
    
#else    

#if  ADDING_CYCLE_TIME == 0
	if(battery.rx_len > 58) battery.rx_len = 0;

	battery.rx_buf[battery.rx_len++] = data;
	
	switch(battery.rx_len)
	{
		case 1:
			if(battery.rx_buf[0] != addr) battery.rx_len = 0;
			break;
		case 2:
			if(battery.rx_buf[1] != 0x03) battery.rx_len = 0;
			break;
		case 3:
			if(battery.rx_buf[2] != 0x36) battery.rx_len = 0;
			break;
		case 59:
			battery.rx_state = 1;
			battery.rx_len = 0;
            battery.ask_times = 0;
			battery.rx_success = 1;
			break;
		default:
			break;
	
	}
    
#else    
	if(battery.rx_len > 66) battery.rx_len = 0;

	battery.rx_buf[battery.rx_len++] = data;
	
	switch(battery.rx_len)
	{
		case 1:
			if(battery.rx_buf[0] != addr) battery.rx_len = 0;
			break;
		case 2:
			if(battery.rx_buf[1] != 0x03) battery.rx_len = 0;
			break;
		case 3:
			if(battery.rx_buf[2] != 0x3E) battery.rx_len = 0;
			break;
		case 67:
			battery.rx_state = 1;
			battery.rx_len = 0;
            battery.ask_times = 0;
			battery.rx_success = 1;
			break;
		default:
			break;
	
	}
#endif //ADDING_CYCLE_TIME    
#endif //EXPORT_35AH_BAT
}


/**
******************************
*@brief 	电芯最大压差
*@param 	
*@return 	
******************************
*/
static void bat_cell_V_max_defference(void)
{
    unsigned char i = 0;
    unsigned short max_cell_voltage = battery.cell_voltage[0];
    unsigned short min_cell_voltage = battery.cell_voltage[0];
    for(i = 1; i < 15; i++)
    {
        if(max_cell_voltage < battery.cell_voltage[i])
        {
            max_cell_voltage = battery.cell_voltage[i];
        }
        if(min_cell_voltage > battery.cell_voltage[i])
        {
            min_cell_voltage = battery.cell_voltage[i];
        }        
    }
    battery.cell_max_v_difference = max_cell_voltage - min_cell_voltage;

}

/**
*********************************
* @brief    解析电池数据
* @param    
* @return
*********************************
*/

static void RongN_bat_handle_received_data(void)
{
    unsigned int RecCRC = 0;
#if EXPORT_35AH_BAT == 1
    unsigned char i,j;	
	if(!battery.rx_state) //接收未完成
	{
		return;
	}
	battery.rx_state = 0;    
	RecCRC = battery.rx_buf[58] << 8 | battery.rx_buf[57];
	if(RecCRC != CRC16_MB(battery.rx_buf,57))
	{
		return;
	}
	battery.voltage = (battery.rx_buf[3]<<8 | battery.rx_buf[4])/10;       // *0.1 = V
//	battery.percentage = battery.rx_buf[15]<<8 | battery.rx_buf[16];       // *0.1 = p
    battery.percentage = battery.rx_buf[48]*10;                            
	battery.current = (battery.rx_buf[5]<<8 | battery.rx_buf[6])/10;            // *0.1 = A
    battery.cycle_times = battery.rx_buf[55] << 8 | battery.rx_buf[56];    // *1 = t
    battery.min_temp = (battery.rx_buf[41]<<8 | battery.rx_buf[42]) - 2731;// *0.1 = °
    battery.max_temp = (battery.rx_buf[43]<<8 | battery.rx_buf[44]) - 2731;// *0.1 = °
    //电芯电压mv
    j = 0;
    for(i = 9; i < 39; i++)
    {
        battery.cell_voltage[j] = battery.rx_buf[i] << 8 | battery.rx_buf[i+1];        
        if(++j > 15) j = 0;
        i++;
    }
    bat_cell_V_max_defference(); 
    
    
#else    
    
#if  ADDING_CYCLE_TIME == 0
    
	if(!battery.rx_state) //接收未完成
	{
		return;
	}
	battery.rx_state = 0;
	
	RecCRC = battery.rx_buf[58] << 8 | battery.rx_buf[57];
	if(RecCRC != CRC16_MB(battery.rx_buf,57))
	{
		return;
	}
	
	battery.voltage = battery.rx_buf[11]<<8 | battery.rx_buf[12]; // *0.1V
	battery.percentage = battery.rx_buf[15]<<8 | battery.rx_buf[16];// *1%
	battery.current = battery.rx_buf[13]<<8 | battery.rx_buf[14];
//	if(battery.current&0x8000) battery.current = 0-battery.current;	   
#else
    unsigned char i,j;	
	if(!battery.rx_state) //接收未完成
	{
		return;
	}
	battery.rx_state = 0;
	
	RecCRC = battery.rx_buf[66] << 8 | battery.rx_buf[65];
	if(RecCRC != CRC16_MB(battery.rx_buf,65))
	{
		return;
	}
	
	battery.voltage = battery.rx_buf[11]<<8 | battery.rx_buf[12];       // *0.1 = V
	battery.percentage = battery.rx_buf[15]<<8 | battery.rx_buf[16];    // *0.1 = p
	battery.current = battery.rx_buf[13]<<8 | battery.rx_buf[14];       // *0.1 = A
    battery.cycle_times = battery.rx_buf[63] << 8 | battery.rx_buf[64]; // *1 = t
    battery.min_temp = battery.rx_buf[51]<<8 | battery.rx_buf[52];      // *0.1 = °
    battery.max_temp = battery.rx_buf[53]<<8 | battery.rx_buf[54];      // *0.1 = °
    //电芯电压mv
    j = 0;
    for(i = 19; i < 50; i++)
    {
        battery.cell_voltage[j] = battery.rx_buf[i] << 8 | battery.rx_buf[i+1];        
        if(++j > 15) j = 0;
        i++;
    }
    bat_cell_V_max_defference();
#endif //ADDING_CYCLE_TIME
#endif //EXPORT_35AH_BAT

}


#endif //BATTYPE


/* ============================================================
 * 接口函数
 * ============================================================ */

/**
*********************************
* @brief    电池电压电量等信息查询(发送查询指令)
* @param
* @return
*********************************
*/
void battery_read_data(void)
{
	pthread_mutex_lock(&Battery_mutex);

	memset(battery.rx_buf, 0, sizeof(battery.rx_buf)); //清空接收数组
	battery.rx_len = 0;
	
#if BATTYPE == 0    //派力电池
	
    switch(battery.polling_step)
    {
        case 0: //获取电压电量
            PL_battery_percentage_inquire();
            battery.commu_times++;
            if(battery.info_type == 1)  battery.polling_step++;           
            break;
        case 1: //获取温度
            PL_battery_tmp_inquire();
            battery.commu_times++;
            if(battery.info_type == 2)  battery.polling_step++;
            break;
        case 2: //获取充放电状态
            PL_battery_state_inquire();
            battery.commu_times++;
            if(battery.info_type == 3)  battery.polling_step = 0;
            break;
        default:
            break;
    }
	
#elif BATTYPE == 1
	
    RongN_bat_read_data(BAT485ADDR);
	
#elif BATTYPE == 2

#endif

	pthread_mutex_unlock(&Battery_mutex);
}

/**
*********************************
* @brief    电池数据接收(读取串口数据并分发给协议接收函数)
* @param
* @return
*********************************
*/
void battery_receive_usart_data(void)
{
    unsigned char byte_data = 0;
    int read_ret = 0;

    if (battery_serial_fd < 0) {
        return;
    }

    while (1)
    {
        read_ret = battery_serial_receive_byte(&byte_data);
        if (read_ret <= 0) {
            break;
        }

        pthread_mutex_lock(&Battery_mutex);
#if BATTYPE == 0    //派力电池
        PL_bat_data_receive(BAT485ADDR, byte_data);
#elif BATTYPE == 1
        RongN_bat_receive_usart_data(BAT485ADDR, byte_data);
#elif BATTYPE == 2
#endif
        pthread_mutex_unlock(&Battery_mutex);
    }
}

/**
*********************************
* @brief    电池数据解析
* @param
* @return
*********************************
*/
void battery_handle_received_data(void)
{
    pthread_mutex_lock(&Battery_mutex);
#if BATTYPE == 0    //派力电池
	
    PL_bat_info_analyze();
	
#elif BATTYPE == 1
	
    RongN_bat_handle_received_data();	

#elif BATTYPE == 2

#endif
    pthread_mutex_unlock(&Battery_mutex);
}

/* ============================================================
 * 接收线程
 * ============================================================ */
static void *Battery_receive_thread(void *arg)
{
    LOG_INFO("battery.c: Battery receive thread started\n");

    while (battery_recv_thread_running)
    {
        /* 实时读取串口数据并解析 */
        battery_receive_usart_data();
        battery_handle_received_data();

        /* 极短延时避免空转占用CPU */
        usleep(1000);
    }

    LOG_INFO("battery.c: Battery receive thread stopped\n");
    return NULL;
}

/* ============================================================
 * 发送线程: 周期发送查询指令并检查通讯超时
 * ============================================================ */
static void *Battery_send_thread(void *arg)
{
    LOG_INFO("battery.c: Battery send thread started\n");

    last_valid_recv_time = time(NULL);

    while (battery_send_thread_running)
    {
        /* 1. 发送电池查询指令 */
        battery_read_data();

        /* 2. 通讯超时检查 */
        pthread_mutex_lock(&Battery_mutex);
        if (battery.rx_success == 1) {
            last_valid_recv_time = time(NULL);
            battery.rx_success = 0; //清除标志,等待下一包
        }
        if ((time(NULL) - last_valid_recv_time) >= BAT_COMM_TIMEOUT_S) {
            if (battery.commu_timeout == 0) {
                LOG_WARN("battery.c: Communication timeout (%ld seconds)\n",
                         (long)(time(NULL) - last_valid_recv_time));
            }
            battery.commu_timeout = 1;
            
        } else {
            battery.commu_timeout = 0;
        }
        pthread_mutex_unlock(&Battery_mutex);

        usleep(BAT_SEND_INTERVAL_US);
    }

    LOG_INFO("battery.c: Battery send thread stopped\n");
    return NULL;
}

/**
 * @brief 电池驱动初始化: 打开串口并启动收发线程
 * @return 0-成功, -1-失败
 */
int Battery_Init(void)
{
    if (init_battery_mutex() != 0) {
        return -1;
    }

    memset(&battery, 0, sizeof(Battery_t));

    /* 打开串口 /dev/ttyXRUSB0, 9600 */
    if (open_battery_serial() != 0) {
        destroy_battery_mutex();
        return -1;
    }

    /* 创建接收线程 */
    battery_recv_thread_running = 1;
    if (pthread_create(&battery_recv_thread_id, NULL, Battery_receive_thread, NULL) != 0) {
        perror("battery.c: Battery_Init - Failed to create receive thread");
        battery_recv_thread_running = 0;
        close_battery_serial();
        destroy_battery_mutex();
        return -1;
    }

    /* 创建发送线程 */
    battery_send_thread_running = 1;
    if (pthread_create(&battery_send_thread_id, NULL, Battery_send_thread, NULL) != 0) {
        perror("battery.c: Battery_Init - Failed to create send thread");
        battery_send_thread_running = 0;
        battery_recv_thread_running = 0;
        pthread_join(battery_recv_thread_id, NULL);
        close_battery_serial();
        destroy_battery_mutex();
        return -1;
    }

    LOG_INFO("battery.c: Battery_Init success, device=%s baudrate=9600\n", SERIAL_4851_DEV);
    return 0;
}

/**
 * @brief 电池驱动关闭: 停止线程并关闭串口
 * @return 0-成功, -1-失败
 */
int Battery_Close(void)
{
    /* 停止发送线程 */
    if (battery_send_thread_running) {
        battery_send_thread_running = 0;
        pthread_join(battery_send_thread_id, NULL);
        battery_send_thread_id = 0;
    }

    /* 停止接收线程 */
    if (battery_recv_thread_running) {
        battery_recv_thread_running = 0;
        pthread_join(battery_recv_thread_id, NULL);
        battery_recv_thread_id = 0;
    }

    close_battery_serial();
    destroy_battery_mutex();

    LOG_INFO("battery.c: Battery_Close success\n");
    return 0;
}

/**
 * @brief 获取电池数据(线程安全拷贝)
 * @param data - 输出的电池数据结构体指针
 */
void Get_Battery_Data(Battery_t *data)
{
    if (data == NULL) {
        return;
    }
    pthread_mutex_lock(&Battery_mutex);
    memcpy(data, &battery, sizeof(Battery_t));
    pthread_mutex_unlock(&Battery_mutex);
}

/**
 * @brief 清空电池数据
 */
void Clear_Battery_Data(void)
{
    pthread_mutex_lock(&Battery_mutex);
    memset(&battery, 0, sizeof(Battery_t));
    pthread_mutex_unlock(&Battery_mutex);
}

