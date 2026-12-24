#include "scan.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <termios.h>
#include <errno.h>
#include <time.h>
#include <sys/ioctl.h>
#include <math.h>
#include "pthread.h"
#include "../../app/distance_calculator.h"
#include "../../common/log.h"

// 全局变量
int scan_serial_fd = -1;
scan_t scan;
scan_data_t scan_data;

// Scan线程句柄
static pthread_t scan_thread_id = 0;
static pthread_t scan_send_thread_id = 0;
// 线程运行标志
static volatile int scan_thread_running = 0;
static volatile int scan_send_thread_running = 0;
// 互斥锁
pthread_mutex_t Scan_mutex;
pthread_mutex_t Scan_mutex2;
// 互斥锁初始化标志
static volatile int scan_mutex_initialized = 0;

// Scan统计信息
typedef struct {
    unsigned long total_frames;      // 总帧数
    unsigned long crc_errors;        // CRC错误帧数
    unsigned long parse_errors;      // 解析错误帧数
    unsigned long read_errors;       // 读取错误次数
    unsigned long bytes_read;        // 总读取字节数
    time_t last_valid_time;          // 最后收到有效帧的时间戳
    int commu_timeout;               // 通讯超时标志（0-正常，1-超时）
} scan_stats_t;

static scan_stats_t scan_stats = {0};

// 串口配置参数（根据实际硬件调整）
#define BAUDRATE B115200          // 波特率
#define SERIAL_TIMEOUT_US 20000   // 串口读取超时时间(20ms)



/**
 * @brief Modbus CRC16 计算函数（标准Modbus RTU CRC）
 * @param data - 待计算CRC的数据缓冲区
 * @param length - 数据长度
 * @return 计算得到的CRC16校验码
 */
static unsigned short CRC16_MB(const unsigned char *data, unsigned int length)
{
    unsigned short crc = 0xFFFF;
    unsigned int i, j;

    // 参数校验
    if (data == NULL || length == 0) {
        LOG_INFO("CRC16_MB error - invalid parameters\n");
        return 0;
    }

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


/**
**************************
*@brief 	RFID行走校正
*@param 	
*@return 	
**************************
*/
// 对齐 shuttle-本地任务 / shuttle-本地任务-vis 转弯板中心距（1450mm）
#define H_TURNING_BORD_DISTANCE 1450

static void RFID_runH_adjust_distance(unsigned char barcode_Y)
{            
    unsigned char run_begin = 0;
    float record_hrun_v = 0.0f;
    can_data_t CanHrun={0};


	pthread_mutex_lock(&RamData_mutex);	
	run_begin = RamData.run_begin;
    pthread_mutex_unlock(&RamData_mutex);  
    pthread_mutex_lock(&Scan_mutex2);
    record_hrun_v = scan.record_hrun_v;
	pthread_mutex_unlock(&Scan_mutex2);  
    if(fabs(record_hrun_v) > FlashInfo.runH_Vmax+0.5)
    {
        record_hrun_v = FlashInfo.runH_Vmax;
    }

    if(run_begin != order_run_Cross) 
    {
        return;              
    }
    // if(fabs(RamData.Hrun_s_commd_record)<10000)  //小于10米，不变址
    // {
    //     return;
    // }
    float DecDistance_KZ = FlashInfo.runH_s0;
    if((DecDistance_KZ<1.0f) || (DecDistance_KZ>1.015f)) DecDistance_KZ = 1.012f; //提前减速位移系数
    unsigned char ask_times = 1;
    pthread_mutex_lock(&Scan_mutex2);
    ask_times=scan.ask_times; 
    pthread_mutex_unlock(&Scan_mutex2);

    scan.special_distance = 0;
    //获取编码器值
    Get_Can_Data(&CanHrun);             

    {
        scan.encode_check_flag = 0; //编码标志位         
                                     
        if(RamData.h_run_s_commd < 0)//距离小于0 向左走  Y递增
        { 
            if((RamData.TP_end_id[1]-barcode_Y) < 1 )
            {
                return;
            }						
                                        
            if((FlashInfo.flex_s_omore == 0 && RamData.hasrack==1) ||\
               (FlashInfo.flex_s_omore == 1 && (g_IO.Front_thing || g_IO.Back_thing))
              )
            {
               
                //有货  距离 = 已走 + 剩余/载重系数 - 偏移   
                scan.run_command = CanHrun.Hrun +((barcode_Y - RamData.TP_end_id[1])*H_TURNING_BORD_DISTANCE - scan.special_distance)/DecDistance_KZ  + ask_times*(fabs(record_hrun_v)*0.030f*1000) ;							
            }else{
                //无货  距离 = 已走 + 剩余  -  偏移
                scan.run_command = CanHrun.Hrun +(barcode_Y - RamData.TP_end_id[1])*H_TURNING_BORD_DISTANCE - scan.special_distance + ask_times*(fabs(record_hrun_v)*0.030f*1000);
            }
            LOG_INFO("矫正计算：距离%f = 已走值%f + (条码值%d - 终点值%d)*一格距离%d - 特殊距离%d +查询次数%d*(速度%f*0.030*1000)\r\n", scan.run_command, CanHrun.Hrun,barcode_Y, RamData.TP_end_id[1], H_TURNING_BORD_DISTANCE, scan.special_distance, ask_times, record_hrun_v);
            if(scan.run_command >= 0) return;
            if(fabs(scan.run_command) > (fabs(RamData.Hrun_s_commd_record)+30) || fabs(scan.run_command) < (fabs(RamData.Hrun_s_commd_record)-700)) return;            
            RamData.h_run_s_commd = scan.run_command;
            LOG_INFO("矫正成功：校正值=%f\r\n", RamData.h_run_s_commd);
            scan.encode_check_state = 1;
            // CANsend.flag = 0;  
        }else{
            
            //距离大于0 向右走  y递减
            if(( barcode_Y - RamData.TP_end_id[1] ) < 1 ) 
            {
                // LOG_INFO("扫码退出，终点值小于等于扫码值,\r\n");
                return;
            }
            
            if((FlashInfo.flex_s_omore == 0 && RamData.hasrack==1) ||\
               (FlashInfo.flex_s_omore == 1 && (g_IO.Front_thing || g_IO.Back_thing))
              ) 
            {
                scan.run_command = CanHrun.Hrun +((barcode_Y-RamData.TP_end_id[1])*H_TURNING_BORD_DISTANCE + scan.special_distance)/DecDistance_KZ  - ask_times*(fabs(record_hrun_v)*0.015f*1000); //终点            
            }else{
                scan.run_command = CanHrun.Hrun +(barcode_Y-RamData.TP_end_id[1])*H_TURNING_BORD_DISTANCE + scan.special_distance - ask_times*(fabs(record_hrun_v)*0.015f*1000); 
            }
            LOG_INFO("矫正计算：距离%f = 已走值%f + (条码值%d - 终点值%d)*一格距离%d - 特殊距离%d -查询次数%d*(速度%f*0.015*1000)\r\n", scan.run_command, CanHrun.Hrun,barcode_Y, RamData.TP_end_id[1], H_TURNING_BORD_DISTANCE, scan.special_distance, ask_times, record_hrun_v);
            if(scan.run_command <= 0) return;
            if(fabs(scan.run_command) > (fabs(RamData.Hrun_s_commd_record)+30) || fabs(scan.run_command) < (fabs(RamData.Hrun_s_commd_record)-700)) return;
            RamData.h_run_s_commd = scan.run_command;    
            LOG_INFO("矫正成功：校正值=%f\r\n", RamData.h_run_s_commd);        
            scan.encode_check_state = 1;
            // CANsend.flag = 0;          
        } 
       
    }
 
    
			
}

static void RFID_runH_adjust_distance_from_map(unsigned char barcode_X,unsigned char barcode_Y,unsigned char barcode_Z)
{

    unsigned char run_begin = 0;
    float record_hrun_v = 0.0f;

	pthread_mutex_lock(&RamData_mutex);	
	run_begin = RamData.run_begin;
    record_hrun_v = scan.record_hrun_v;
	pthread_mutex_unlock(&RamData_mutex);    

    if(run_begin != order_run_Cross) 
    {
        return;              
    }    
    
    //获取编码器值
    can_data_t CanHrun={0};
    Get_Can_Data(&CanHrun); 

    //获取剩余距离
    int remain_distance = 0;
    char pointA[12]={0};
    char pointB[12]={0};
    //获取当前坐标
    sprintf(pointA,"%d/%d/%d",barcode_X,barcode_Y,barcode_Z);
    // 获取终点坐标
    sprintf(pointB,"%d/%d/%d",RamData.TP_end_id[0],RamData.TP_end_id[1],RamData.TP_end_id[2]);
    //输入格式1/1/1  1/2/1
    if((remain_distance = GetDistanceFromLocal(pointA, pointB)) < 0)
    {
        LOG_INFO("scan adjust get map data error\r\n");
        return;    
    }    

    //获取减速位移系数
    float DecDistance_KZ = FlashInfo.runH_s0;
    if((DecDistance_KZ<1.0f) || (DecDistance_KZ>1.015f)) DecDistance_KZ = 1.012f; //提前减速位移系数
    
    //查询次数
    unsigned char ask_times = 1;
    pthread_mutex_lock(&Scan_mutex2);
    ask_times=scan.ask_times; 
    pthread_mutex_unlock(&Scan_mutex2);

    if(RamData.h_run_s_commd < 0)//距离小于0 向左走  Y递增
    {
        if ((RamData.TP_end_id[1] - barcode_Y) < 0)
        {
            return;
        }

        if((FlashInfo.flex_s_omore == 0 && RamData.hasrack==1) ||\
            (FlashInfo.flex_s_omore == 1 && (g_IO.Front_thing || g_IO.Back_thing))
            )
        {              
            //有货  距离 = 已走 + 剩余/载重系数 - 偏移   
            scan.run_command = CanHrun.Hrun - remain_distance/DecDistance_KZ  + ask_times*(fabs(record_hrun_v)*0.030f*1000) ;							
        }else{
            //无货  距离 = 已走 + 剩余  -  偏移
            scan.run_command = CanHrun.Hrun - remain_distance + ask_times*(fabs(record_hrun_v)*0.030f*1000);
        }
        LOG_INFO("map横行校正值scan.run_command=%f,CanHrun.Hrun=%f,barcode_Y=%d,RamData.TP_end_id[1]=%d,\r\n",scan.run_command,CanHrun.Hrun,barcode_Y,RamData.TP_end_id[1]);
        LOG_INFO("remain_distance=%d,scan.ask_times=%d,scan.record_hrun_v=%f\r\n",remain_distance,ask_times,record_hrun_v);
        if(scan.run_command >= 0) return;
        if(fabs(scan.run_command) > (fabs(RamData.Hrun_s_commd_record)+30) || fabs(scan.run_command) < (fabs(RamData.Hrun_s_commd_record)-700)) return;            
        RamData.h_run_s_commd = scan.run_command;
        // LOG_INFO("矫正成功：校正值=%f\r\n", RamData.h_run_s_commd);
        scan.encode_check_state = 1;
        // CANsend.flag = 0;  
    }else{
        
        //距离大于0 向右走  y递减
        if(( barcode_Y - RamData.TP_end_id[1] ) < 1 ) 
        {
            // LOG_INFO("扫码退出，终点值小于等于扫码值,\r\n");
            return;
        }
        
        if((FlashInfo.flex_s_omore == 0 && RamData.hasrack==1) ||\
            (FlashInfo.flex_s_omore == 1 && (g_IO.Front_thing || g_IO.Back_thing))
            ) 
        {
            scan.run_command = CanHrun.Hrun + remain_distance/DecDistance_KZ  - ask_times*(fabs(record_hrun_v)*0.015f*1000); //终点            
        }else{
            scan.run_command = CanHrun.Hrun + remain_distance - ask_times*(fabs(record_hrun_v)*0.015f*1000); 
        }
        LOG_INFO("map横行校正值scan.run_command=%f,CanHrun.Hrun=%f,barcode_Y=%d,RamData.TP_end_id[1]=%d,\r\n",scan.run_command,CanHrun.Hrun,barcode_Y,RamData.TP_end_id[1]);
        LOG_INFO("remain_distance=%d,scan.ask_times=%d,scan.record_hrun_v=%f\r\n",remain_distance,ask_times,record_hrun_v);
        if(scan.run_command <= 0) return;
        if(fabs(scan.run_command) > (fabs(RamData.Hrun_s_commd_record)+30) || fabs(scan.run_command) < (fabs(RamData.Hrun_s_commd_record)-700)) return;
        RamData.h_run_s_commd = scan.run_command;    
        // LOG_INFO("矫正成功：校正值=%f\r\n", RamData.h_run_s_commd);        
        scan.encode_check_state = 1;
        // CANsend.flag = 0;          
    }    
}



/**
 * @brief 串口配置函数
 * @param fd - 串口文件描述符
 * @return 0-成功，-1-失败
 *
 * 该函数配置串口参数：波特率115200，8N1格式（8位数据位，无校验，1位停止位）。
 * 采用原始模式（非规范模式），关闭所有字符转换。
 */
static int configure_serial(int fd)
{
    struct termios options;

    // 参数校验
    if (fd < 0) {
        fprintf(stderr, "scan.c: configure_serial error - Invalid file descriptor %d\n", fd);
        return -1;
    }

    if (tcgetattr(fd, &options) != 0) {
        perror("scan.c: configure_serial - tcgetattr failed");
        return -1;
    }

    // 配置波特率 115200
    cfsetispeed(&options, BAUDRATE);
    cfsetospeed(&options, BAUDRATE);

    // 8N1 配置（8位数据位，无校验，1位停止位）
    options.c_cflag &= ~PARENB;    // 无校验位
    options.c_cflag &= ~CSTOPB;    // 1位停止位
    options.c_cflag &= ~CSIZE;     // 清空数据位配置
    options.c_cflag |= CS8;        // 8位数据位
    options.c_cflag |= CREAD;      // 启用接收
    options.c_cflag |= CLOCAL;     // 忽略调制解调器控制线
    options.c_cflag &= ~CRTSCTS;   // 禁用硬件流控

    // 原始模式（非规范模式）- 关键修复：关闭所有字符转换
    options.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG | ICRNL | INLCR | IGNCR);
    options.c_oflag &= ~(OPOST | ONLCR | OCRNL | ONOCR | ONLRET);
    options.c_iflag &= ~(IXON | IXOFF | IXANY | ICRNL | INLCR | IGNCR);

    // 读取超时配置：VMIN=0（非阻塞），VTIME=1（100ms超时）
    options.c_cc[VMIN] = 0;
    options.c_cc[VTIME] = 1;

    // 清空缓冲区并应用配置
    tcflush(fd, TCIOFLUSH);
    if (tcsetattr(fd, TCSANOW, &options) != 0) {
        perror("scan.c: configure_serial - tcsetattr failed");
        return -1;
    }

    LOG_INFO("scan.c: Serial port configured (115200 8N1)\n");
    return 0;
}

/**
 * @brief 串口发送数据函数
 * @param fd - 串口文件描述符
 * @param buf - 待发送的数据缓冲区
 * @param len - 数据长度
 * @return 发送的字节数，失败返回-1
 */
static int serial_send_data(int fd, unsigned char *buf, int len)
{
    // 参数校验
    if (fd < 0) {
        fprintf(stderr, "scan.c: serial_send_data error - Serial port not opened\n");
        return -1;
    }

    if (buf == NULL || len <= 0) {
        fprintf(stderr, "scan.c: serial_send_data error - invalid parameters\n");
        return -1;
    }

    // 设置485为发送模式（根据硬件实际引脚修改）
    // IO_Set(485_DIR_PIN, 1); // 示例：1=发送，0=接收

    ssize_t ret = write(fd, buf, len);
    if (ret < 0) {
        perror("scan.c: serial_send_data - Serial write failed");
        // 恢复接收模式
        // IO_Set(485_DIR_PIN, 0);
        return -1;
    }

    // 等待数据发送完成
    tcdrain(fd);

    // 恢复485为接收模式
    // IO_Set(485_DIR_PIN, 0);

    return ret;
}

/**
 * @brief 串口接收单字节数据
 * @param fd - 串口文件描述符
 * @param data - 接收数据的指针
 * @return 接收的字节数（0-无数据，1-成功，-1-失败）
 */
static int serial_receive_byte(int fd, unsigned char *data)
{
    // 参数校验
    if (fd < 0 || data == NULL) {
        return -1;
    }

    // 设置超时（非阻塞读取）
    struct timeval timeout = {0, SERIAL_TIMEOUT_US};
    fd_set read_fds;

    FD_ZERO(&read_fds);
    FD_SET(fd, &read_fds);

    // 等待串口有数据可读
    int ret = select(fd + 1, &read_fds, NULL, NULL, &timeout);
    if (ret < 0) {
        perror("scan.c: serial_receive_byte - Serial select error");
        return -1;
    } else if (ret == 0) {
        // 超时，无数据
        return 0;
    }

    // 读取1个字节
    ssize_t bytes_read = read(fd, data, 1);
    if (bytes_read < 0) {
        perror("scan.c: serial_receive_byte - Serial read failed");
        return -1;
    }

    return bytes_read;
}



/**
 * @brief 打开并配置4852串口
 * @return 无返回值
 *
 * 该函数打开串口设备文件并配置串口参数。
 * 如果打开或配置失败，会打印错误信息并退出程序。
 */
void Open_Set_Serial_4852(void)
{
    // 防止重复打开
    if (scan_serial_fd >= 0) {
        LOG_INFO("scan.c: Serial port already opened (fd=%d)\n", scan_serial_fd);
        return;
    }

    // 打开串口设备（读写模式、非控制终端、非阻塞模式）
    scan_serial_fd = open(SERIAL_4852_DEV, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (scan_serial_fd < 0) {
        perror("scan.c: Open_Set_Serial_4852 - Failed to open serial port");
        exit(EXIT_FAILURE);
    }

    LOG_INFO("scan.c: Serial port %s opened (fd=%d)\n", SERIAL_4852_DEV, scan_serial_fd);

    // 配置串口参数
    if (configure_serial(scan_serial_fd) < 0) {
        LOG_INFO( "Open_Set_Serial_4852 - Failed to configure serial port\n");
        close(scan_serial_fd);
        scan_serial_fd = -1;
        exit(EXIT_FAILURE);
    }

    LOG_INFO("scan.c: Serial port configured successfully\n");
}


#if SCANTYPE == 0 // 0--索迪龙  1--待定

/**
 * @brief 读取认址板数据（Modbus读寄存器指令）
 * @param addr - 485通讯地址
 * @return 无返回值
 *
 * 该函数构建Modbus RTU读寄存器请求帧（功能码0x03，读取4个寄存器）。
 */
static void SODRON_read_data(unsigned char addr)
{
    unsigned short crc16 = 0;

    // 参数校验
    if (scan_serial_fd < 0) {
        LOG_INFO( "scan.c: SODRON_read_data - Serial port not opened\n");
        return;
    }

    scan.tx_len = 0;
    scan.tx_buf[scan.tx_len++] = addr;        // 从站地址
    scan.tx_buf[scan.tx_len++] = 0x03;       // 功能码：读保持寄存器
    scan.tx_buf[scan.tx_len++] = 0x00;       // 起始地址高字节
    scan.tx_buf[scan.tx_len++] = 0x20;       // 起始地址低字节 (0x0020)
    scan.tx_buf[scan.tx_len++] = 0x00;       // 寄存器数量高字节
    scan.tx_buf[scan.tx_len++] = 0x04;       // 寄存器数量低字节 (4个寄存器)

    // 计算CRC
    crc16 = CRC16_MB(scan.tx_buf, scan.tx_len);
    scan.tx_buf[scan.tx_len++] = crc16 & 0xFF;        // CRC低字节
    scan.tx_buf[scan.tx_len++] = (crc16 >> 8) & 0xFF; // CRC高字节

    // 发送数据到4851串口
    serial_send_data(scan_serial_fd, scan.tx_buf, scan.tx_len);
    //加锁
    pthread_mutex_lock(&Scan_mutex2);
    scan.ask_times++;
    pthread_mutex_unlock(&Scan_mutex2);
}

/**
 * @brief 将数据写入认址板（Modbus写寄存器指令）
 * @param addr - 485通讯地址
 * @param data - 待写入的数据缓冲区
 * @param dataLen - 写入数据长度
 * @return 无返回值
 *
 * 该函数构建Modbus RTU写寄存器请求帧（功能码0x10，写多个寄存器）。
 */
static void SODRON_write_data(unsigned char addr, unsigned char *data, unsigned char dataLen)
{
    unsigned char i = 0;
    unsigned short crc16 = 0;

    // 参数校验
    if (scan_serial_fd < 0) {
        LOG_INFO("scan.c: SODRON_write_data - Serial port not opened\n");
        return;
    }

    if (data == NULL || dataLen == 0) {
        LOG_INFO("scan.c: SODRON_write_data - Invalid parameters\n");
        return;
    }

    scan.tx_len = 0;
    scan.tx_buf[scan.tx_len++] = addr;        // 从站地址
    scan.tx_buf[scan.tx_len++] = 0x10;       // 功能码：写多个寄存器
    scan.tx_buf[scan.tx_len++] = 0x00;       // 起始地址高字节
    scan.tx_buf[scan.tx_len++] = 0x20;       // 起始地址低字节 (0x0020)
    scan.tx_buf[scan.tx_len++] = 0x00;       // 寄存器数量高字节
    scan.tx_buf[scan.tx_len++] = 0x04;       // 寄存器数量低字节 (4个寄存器)
    scan.tx_buf[scan.tx_len++] = dataLen;     // 字节计数

    // 写入数据
    for (i = 0; i < dataLen; i++) {
        scan.tx_buf[scan.tx_len++] = *data++;
    }

    // 计算CRC
    crc16 = CRC16_MB(scan.tx_buf, scan.tx_len);
    scan.tx_buf[scan.tx_len++] = crc16 & 0xFF;        // CRC低字节
    scan.tx_buf[scan.tx_len++] = (crc16 >> 8) & 0xFF; // CRC高字节

    // 发送数据到4852串口
    serial_send_data(scan_serial_fd, scan.tx_buf, scan.tx_len);
}

/**
 * @brief 索迪龙扫码数据解析（单字节）
 * @param data - 接收到的单字节数据
 * @return 无返回值
 *
 * 该函数使用状态机逐字节解析Modbus RTU响应帧（13字节：地址+功能码+字节数+数据+CRC）。
 */
static void SODRON_receive_usart_data(unsigned char data)
{
    // 防止缓冲区溢出
    if (scan.rx_len > 12) {
        scan.rx_len = 0;
    }
    scan.rec_buf[scan.rx_len++] = data;

    switch (scan.rx_len)
    {
        case 1: // 地址校验（默认02）
            if (scan.rec_buf[0] != 0x02) {
                scan.rx_len = 0;
            }
            break;
        case 2: // 功能码校验（03为读数据响应）
            if (scan.rec_buf[1] != 0x03) {
                scan.rx_len = 0;
            }
            break;
        case 3: // 数据长度校验（固定08）
            if (scan.rec_buf[2] != 0x08) {
                scan.rx_len = 0;
            }
            break;
        case 13: // 一包数据接收完成
        {
            // 验证CRC
            unsigned short crc_received = (scan.rec_buf[12] << 8) | scan.rec_buf[11];
            unsigned short crc_calculated = CRC16_MB(scan.rec_buf, 11);

            if (crc_received != crc_calculated) 
            {
                scan_stats.crc_errors++;
                scan.rx_len = 0;
                break;
            }

            scan.rx_len = 0;
            scan.rx_sta = 1;           // 接收完成标志
            scan.rx_success = 1;       // 接收成功标志
            scan_stats.total_frames++;
            scan_stats.last_valid_time = time(NULL);
            scan_data.commu_timeout = 0;  // 收到有效数据，清除超时标志           

            // 关键数据为空时跳过
            if ((scan.rec_buf[4] == 0) || (scan.rec_buf[6] == 0) || (scan.rec_buf[8] == 0)) 
            {
                //加锁
                pthread_mutex_lock(&Scan_mutex2);
                scan.ask_times = 0; 
                pthread_mutex_unlock(&Scan_mutex2);
                break;
            }

            //新码值，进行扫码校正
            if(scan_data.x == scan.rec_buf[6] && scan_data.y != scan.rec_buf[8])
            {               
                if(FlashInfo.HCorrection_mode == 1)
                {
                    #if Adjust_Distance_From_Map
                    // 检查本地是否有点位文件，有的话基于 map 计算距离
                    if (IsDistanceMapAvailable() )
                    {
                        RFID_runH_adjust_distance_from_map(scan.rec_buf[6], scan.rec_buf[8], scan.rec_buf[10]);
                    }                  
                    #else
                    {
                        RFID_runH_adjust_distance(scan.rec_buf[8]);
                    }
                    #endif
                }               
            }
            // 更新全局数据结构
            pthread_mutex_lock(&Scan_mutex);
            scan_data.property = scan.rec_buf[4];
            scan_data.x = scan.rec_buf[6];
            scan_data.y = scan.rec_buf[8];
            scan_data.z = scan.rec_buf[10];
            scan_data.scan_flag = 1;
            ++scan_data.valid_sequence;
            pthread_mutex_unlock(&Scan_mutex);

            pthread_mutex_lock(&Scan_mutex2);
            scan.ask_times = 0; 
            pthread_mutex_unlock(&Scan_mutex2);            
           

            break;
        }
        default:
            break;
    }
}

/**
 * @brief 配置索迪龙扫码器参数（地址2，记录保持时间2s）
 * @return 无返回值
 *
 * 该函数通过Modbus写多个寄存器指令配置扫码器的工作参数。
 * 仅需在初始化时调用一次。
 */
void Scan_Config(void)
{
    unsigned short crc16 = 0;

    // 参数校验
    if (scan_serial_fd < 0) {
        LOG_INFO("scan.c: Scan_Config - Serial port not opened\n");
        return;
    }

    scan.tx_len = 0;
    scan.tx_buf[scan.tx_len++] = 0x02;  // 从站地址
    scan.tx_buf[scan.tx_len++] = 0x10;  // 功能码：写多个寄存器
    scan.tx_buf[scan.tx_len++] = 0x00;  // 起始地址高字节
    scan.tx_buf[scan.tx_len++] = 0x00;  // 起始地址低字节 (0x0000)
    scan.tx_buf[scan.tx_len++] = 0x00;  // 寄存器数量高字节
    scan.tx_buf[scan.tx_len++] = 0x0C;  // 寄存器数量低字节 (12个寄存器)
    scan.tx_buf[scan.tx_len++] = 0x18;  // 字节计数 (24字节)

    // 配置数据
    scan.tx_buf[scan.tx_len++] = 0x00;
    scan.tx_buf[scan.tx_len++] = 0x02;
    scan.tx_buf[scan.tx_len++] = 0x00;
    scan.tx_buf[scan.tx_len++] = 0x02;
    scan.tx_buf[scan.tx_len++] = 0x00;
    scan.tx_buf[scan.tx_len++] = 0x00;
    scan.tx_buf[scan.tx_len++] = 0x00;
    scan.tx_buf[scan.tx_len++] = 0x00;
    scan.tx_buf[scan.tx_len++] = 0x00;
    scan.tx_buf[scan.tx_len++] = 0x00;
    scan.tx_buf[scan.tx_len++] = 0x01;
    scan.tx_buf[scan.tx_len++] = 0x01;
    scan.tx_buf[scan.tx_len++] = 0x00;
    scan.tx_buf[scan.tx_len++] = 0x20;
    scan.tx_buf[scan.tx_len++] = 0x00;
    scan.tx_buf[scan.tx_len++] = 0x04;
    scan.tx_buf[scan.tx_len++] = 0x00;
    scan.tx_buf[scan.tx_len++] = 0x00;
    scan.tx_buf[scan.tx_len++] = 0x00;
    scan.tx_buf[scan.tx_len++] = 0x00;
    scan.tx_buf[scan.tx_len++] = 0xA5;
    scan.tx_buf[scan.tx_len++] = 0x5A;
    scan.tx_buf[scan.tx_len++] = 0x01;  // 扫码记录保持时间高8位
    scan.tx_buf[scan.tx_len++] = 0x90;  // 扫码记录保持时间低8位 (0x190=400*5ms=2000ms)
    scan.tx_buf[scan.tx_len++] = 0x00;
    scan.tx_buf[scan.tx_len++] = 0x26;

    // 计算CRC
    crc16 = CRC16_MB(scan.tx_buf, scan.tx_len);
    scan.tx_buf[scan.tx_len++] = crc16 & 0xFF;        // CRC低字节
    scan.tx_buf[scan.tx_len++] = (crc16 >> 8) & 0xFF; // CRC高字节

    // 发送配置数据到4851串口
    serial_send_data(scan_serial_fd, scan.tx_buf, scan.tx_len);
}

#elif SCANTYPE == 1 // 待定

/**
 * @brief 读取认址板数据（Modbus读寄存器指令）
 * @param addr - 485通讯地址
 * @return 无返回值
 *
 * 该函数构建Modbus RTU读寄存器请求帧（功能码0x03，读取4个寄存器）。
 */
static void GuoTong_read_data(unsigned char addr)
{
    unsigned short crc16 = 0;

    // 参数校验
    if (scan_serial_fd < 0) {
        LOG_INFO( "scan.c: SODRON_read_data - Serial port not opened\n");
        return;
    }

    scan.tx_len = 0;
    scan.tx_buf[scan.tx_len++] = addr;        // 从站地址
    scan.tx_buf[scan.tx_len++] = 0x03;       // 功能码：读保持寄存器
    scan.tx_buf[scan.tx_len++] = 0x00;       // 起始地址高字节
    scan.tx_buf[scan.tx_len++] = 0x00;       // 起始地址低字节 (0x0000)
    scan.tx_buf[scan.tx_len++] = 0x00;       // 寄存器数量高字节
    scan.tx_buf[scan.tx_len++] = 0x04;       // 寄存器数量低字节 (4个寄存器)

    // 计算CRC
    crc16 = CRC16_MB(scan.tx_buf, scan.tx_len);
    scan.tx_buf[scan.tx_len++] = crc16 & 0xFF;        // CRC低字节
    scan.tx_buf[scan.tx_len++] = (crc16 >> 8) & 0xFF; // CRC高字节

    // 发送数据到4852串口
    serial_send_data(scan_serial_fd, scan.tx_buf, scan.tx_len);
    //加锁
    pthread_mutex_lock(&Scan_mutex2);
    scan.ask_times++;
    pthread_mutex_unlock(&Scan_mutex2);
}

/**
 * @brief 将数据写入认址板（Modbus写寄存器指令）
 * @param addr - 485通讯地址
 * @param data - 待写入的数据缓冲区
 * @param dataLen - 写入数据长度
 * @return 无返回值
 *
 * 该函数构建Modbus RTU写寄存器请求帧（功能码0x10，写多个寄存器）。
 */
static void GuoTong_write_data(unsigned char addr, unsigned char *data, unsigned char dataLen)
{
    unsigned char i = 0;
    unsigned short crc16 = 0;

    // 参数校验
    if (scan_serial_fd < 0) {
        LOG_INFO("scan.c: SODRON_write_data - Serial port not opened\n");
        return;
    }

    if (data == NULL || dataLen == 0) {
        LOG_INFO("scan.c: SODRON_write_data - Invalid parameters\n");
        return;
    }

    scan.tx_len = 0;
    scan.tx_buf[scan.tx_len++] = addr;        // 从站地址
    scan.tx_buf[scan.tx_len++] = 0x10;       // 功能码：写多个寄存器
    scan.tx_buf[scan.tx_len++] = 0x00;       // 起始地址高字节
    scan.tx_buf[scan.tx_len++] = 0x00;       // 起始地址低字节 (0x0020)
    scan.tx_buf[scan.tx_len++] = 0x00;       // 寄存器数量高字节
    scan.tx_buf[scan.tx_len++] = 0x04;       // 寄存器数量低字节 (4个寄存器)
    scan.tx_buf[scan.tx_len++] = dataLen;     // 字节计数

    // 写入数据
    for (i = 0; i < dataLen; i++) 
    {
        scan.tx_buf[scan.tx_len++] = *data++;
    }

    // 计算CRC
    crc16 = CRC16_MB(scan.tx_buf, scan.tx_len);
    scan.tx_buf[scan.tx_len++] = crc16 & 0xFF;        // CRC低字节
    scan.tx_buf[scan.tx_len++] = (crc16 >> 8) & 0xFF; // CRC高字节

    // 发送数据到4852串口
    serial_send_data(scan_serial_fd, scan.tx_buf, scan.tx_len);
}


/**
 * @brief 索迪龙扫码数据解析（单字节）
 * @param data - 接收到的单字节数据
 * @return 无返回值
 *
 * 该函数使用状态机逐字节解析Modbus RTU响应帧（13字节：地址+功能码+字节数+数据+CRC）。
 * 无码值时返回 02 83 04 B0 F3
 */
static void GuoTong_receive_usart_data(unsigned char data)
{
    // 防止缓冲区溢出
    if (scan.rx_len > 12) 
    {
        scan.rx_len = 0;
    }
    scan.rec_buf[scan.rx_len++] = data;

    switch (scan.rx_len)
    {
        case 1: // 地址校验（默认02）
            if (scan.rec_buf[0] != SCAN485ADDR) 
            {
                scan.rx_len = 0;
            }
            break;
        case 2: // 功能码校验（03为读数据响应）
            if (scan.rec_buf[1] != 0x03 && scan.rec_buf[1] != 0x83) 
            {
                scan.rx_len = 0;
            }
            break;
        case 3: // 数据长度校验（固定08）
            if (scan.rec_buf[2] != 0x08 && scan.rec_buf[2] != 0x04) 
            {
                scan.rx_len = 0;
            }
            break;

        case 5:  //未读到芯片
            if(scan.rec_buf[0]==SCAN485ADDR && scan.rec_buf[1]==0x83 && scan.rec_buf[2]==0x04 && scan.rec_buf[3]==0xB0 && scan.rec_buf[4]==0xF3 )
            {
                 scan.rx_sta = 1;           // 接收完成标志
                 scan.rx_len = 0;
                //加锁
                pthread_mutex_lock(&Scan_mutex2);
                scan.ask_times = 0; 
                pthread_mutex_unlock(&Scan_mutex2);                 
            }
            break;



        case 13: // 读到芯片  一包数据接收完成
        {
            // 验证CRC
            unsigned short crc_received = (scan.rec_buf[12] << 8) | scan.rec_buf[11];
            unsigned short crc_calculated = CRC16_MB(scan.rec_buf, 11);

            if (crc_received != crc_calculated) 
            {
                scan_stats.crc_errors++;
                scan.rx_len = 0;
                break;
            }

            scan.rx_len = 0;
            scan.rx_sta = 1;           // 接收完成标志
            scan.rx_success = 1;       // 接收成功标志
            scan_stats.total_frames++;
            scan_stats.last_valid_time = time(NULL);
            scan_data.commu_timeout = 0;  // 收到有效数据，清除超时标志           

            // 关键数据为空时跳过
            if ((scan.rec_buf[4] == 0) || (scan.rec_buf[6] == 0) || (scan.rec_buf[8] == 0)) 
            {
                //加锁
                pthread_mutex_lock(&Scan_mutex2);
                scan.ask_times = 0; 
                pthread_mutex_unlock(&Scan_mutex2);
                break;
            }

            //新码值，进行扫码校正
            if(scan_data.x == scan.rec_buf[6] && scan_data.y != scan.rec_buf[8])
            {               
                if(FlashInfo.HCorrection_mode == 1)
                {
                    #if Adjust_Distance_From_Map
                    // 检查本地是否有点位文件，有的话基于 map 计算距离
                    if (IsDistanceMapAvailable() )
                    {
                        RFID_runH_adjust_distance_from_map(scan.rec_buf[6], scan.rec_buf[8], scan.rec_buf[10]);
                    }                  
                    #else
                    {
                        RFID_runH_adjust_distance(scan.rec_buf[8]);
                    }
                    #endif
                }               
            }
            // 更新全局数据结构
            pthread_mutex_lock(&Scan_mutex);
            scan_data.property = scan.rec_buf[4];
            scan_data.x = scan.rec_buf[6];
            scan_data.y = scan.rec_buf[8];
            scan_data.z = scan.rec_buf[10];
            scan_data.scan_flag = 1;
            ++scan_data.valid_sequence;
            pthread_mutex_unlock(&Scan_mutex);

            pthread_mutex_lock(&Scan_mutex2);
            scan.ask_times = 0; 
            pthread_mutex_unlock(&Scan_mutex2);            
           

            break;
        }
        default:
            break;
    }
}

#endif

/**
 * @brief 批量读取串口数据并交给解析函数处理
 * @param fd - 串口文件描述符
 */
static void serial_receive_and_process_data(int fd)
{
    unsigned char byte_data;
    int read_ret;

    // 参数校验
    if (fd < 0) {
        return;
    }

    // 循环读取所有可用数据
    while (1) 
    {
        read_ret = serial_receive_byte(fd, &byte_data);
        if (read_ret <= 0) 
        {
            break; // 无数据或出错，退出循环
        }

        // 将读取到的字节交给原有的解析函数处理
        #if SCANTYPE == 0
        SODRON_receive_usart_data(byte_data);
        #elif SCANTYPE == 1
        GuoTong_receive_usart_data(byte_data);
        #endif
    }
}


// 接口函数

/**
 * @brief 扫码读数据（对外接口）
 * @return 无返回值
 *
 * 该函数通过4851串口发送Modbus读寄存器指令。
 */
void Scan_Read_Data(void)
{
#if SCANTYPE == 0
    SODRON_read_data(SCAN485ADDR);
#elif SCANTYPE == 1
    GuoTong_read_data(SCAN485ADDR);
#endif
}

/**
 * @brief 扫码写数据（对外接口）
 * @param addr - 485地址
 * @param data - 写入数据地址
 * @param dataLen - 写入数据长度
 * @return 无返回值
 *
 * 该函数通过4851串口发送Modbus写寄存器指令。
 */
void Scan_Write_Data(unsigned char addr, unsigned char *data, unsigned char dataLen)
{
#if SCANTYPE == 0
    SODRON_write_data(addr, data, dataLen);
#elif SCANTYPE == 1
    GuoTong_write_data(addr, data, dataLen);
#endif
}

/**
 * @brief 从4851串口接收并处理数据（核心修改：替代原中断回调）
 * @return 无返回值
 *
 * 该函数主动读取串口数据并交给解析逻辑。
 */
void Scan_Receive_Usart_Data(void)
{
#if SCANTYPE == 0
    // 直接从4851串口读取数据并解析
    if (scan_serial_fd >= 0) {
        serial_receive_and_process_data(scan_serial_fd);
    }
#elif SCANTYPE == 1

#endif
}

/**
 * @brief 处理接收到的扫码数据（对外接口）
 * @return 无返回值
 *
 * 该函数处理接收到的完整扫码数据（含CRC校验、业务逻辑处理）。
 */
void Scan_Handle_Received_Data(void)
{
#if SCANTYPE == 0
//    SODRON_handle_received_data();
#elif SCANTYPE == 1
#endif
}

/**
 * @brief 关闭4851串口
 * @return 无返回值
 *
 * 该函数关闭串口文件描述符。
 */
void Close_4851_Serial(void)
{
    // 检查串口是否已打开
    if (scan_serial_fd >= 0) {
        // 关闭串口文件描述符
        close(scan_serial_fd);
        // 重置文件描述符为无效值，避免重复关闭
        scan_serial_fd = -1;
        LOG_INFO("scan.c: Serial port closed successfully\n");
    } else {
        LOG_INFO( "scan.c: Serial port is not opened\n");
    }
}



/**
 * @brief 清除扫码数据
 * @return 无返回值
 *
 * 该函数清除扫码数据结构体中的所有数据。
 */
void Clear_Scan_Data(void)
{
    pthread_mutex_lock(&Scan_mutex);
    scan_data.property = 0;
    scan_data.x = 0;
    scan_data.y = 0;
    scan_data.z = 0;
    scan_data.scan_flag = 0;
    scan_data.commu_timeout = 0;
    // valid_sequence 是只增不减的扫码序号，复位清码时不回退，防止旧码被误判为新扫码。
    pthread_mutex_unlock(&Scan_mutex);
//    LOG_INFO("scan.c: Clear scan data\n");
}

/**
 * @brief 初始化互斥锁
 * @return 0-成功，-1-失败
 */
static int init_scan_mutex(void)
{
    // 防止重复初始化
    if (scan_mutex_initialized) {
        fprintf(stderr, "scan.c: init_scan_mutex warning - mutex already initialized\n");
        return -1;
    }

    if (pthread_mutex_init(&Scan_mutex, NULL) != 0) {
        perror("scan.c: init_scan_mutex - Failed to init mutex");
        return -1;
    }
    if (pthread_mutex_init(&Scan_mutex2, NULL) != 0) {
        perror("scan.c: init_scan_mutex2 - Failed to init mutex");
        return -1;
    }    

    scan_mutex_initialized = 1;
    LOG_INFO("scan.c: Scan mutex initialized successfully\n");

    return 0;
}

/**
 * @brief 销毁互斥锁
 * @return 0-成功，-1-失败
 */
static int destroy_scan_mutex(void)
{
    if (!scan_mutex_initialized) {
        fprintf(stderr, "scan.c: destroy_scan_mutex warning - mutex not initialized\n");
        return -1;
    }

    if (pthread_mutex_destroy(&Scan_mutex) != 0) {
        perror("scan.c: destroy_scan_mutex - Failed to destroy mutex");
        return -1;
    }
    if (pthread_mutex_destroy(&Scan_mutex2) != 0) {
        perror("scan.c: destroy_scan_mutex2 - Failed to destroy mutex");
        return -1;
    }    

    scan_mutex_initialized = 0;
    LOG_INFO("scan.c: Scan mutex destroyed successfully\n");

    return 0;
}

/**
 * @brief Scan数据接收线程函数
 * @param arg - 线程参数（未使用）
 * @return NULL
 *
 * 该函数在一个独立的线程中持续运行，周期性读取串口数据并更新Scan读码值。
 */
/**
 * @brief Scan接收线程 - 实时接收并解析串口数据
 *
 * 该线程高频轮询串口缓冲区，一旦有数据立即读取并解析，
 * 不做发送请求、不做sleep延迟，确保数据解析的实时性。
 */
static void *Scan_receive_thread(void *arg)
{
    LOG_INFO("scan.c: Scan receive thread started\n");

    while (scan_thread_running)
    {
        // 实时读取串口缓冲区所有可用数据并解析
        if (scan_serial_fd >= 0) 
        {
            serial_receive_and_process_data(scan_serial_fd);
        }

        // 极短延时避免空转占用CPU，同时保证实时性
        usleep(1000);  // 1ms周期，快速响应
    }

    LOG_INFO("scan.c: Scan receive thread stopped\n");
    return NULL;
}

/**
 * @brief Scan发送/请求线程 - 周期性发送Modbus指令并检查超时
 *
 * 该线程按20ms周期发送读码/写码指令，并检查通讯超时状态。
 */
static void *Scan_send_thread(void *arg)
{
    LOG_INFO("scan.c: Scan send thread started\n");

    time_t last_valid_recv_time = time(NULL);
    const int TIMEOUT_SECONDS = 10;  // 通讯超时时间：10秒

    while (scan_send_thread_running)
    {
        // 1. 【发送请求】主动发送读码指令 (Modbus 主站轮询)
        if (scan_data.web_buf_change == 0)
        {
            Scan_Read_Data();
        }
        else if (scan_data.web_buf_change == 1)
        {
            LOG_INFO("正在写码\n");
            scan_data.web_buf[1] = FlashInfo.TP_sacn_point[0];
            scan_data.web_buf[3] = FlashInfo.TP_sacn_point[1];
            scan_data.web_buf[5] = FlashInfo.TP_sacn_point[2];
            scan_data.web_buf[7] = FlashInfo.TP_sacn_point[3];
            Scan_Write_Data(SCAN485ADDR, scan_data.web_buf, 8);
            scan_data.web_buf_change = 0;
            LOG_INFO("写码完成，请读码查看\n");
        }

        // 2. 【状态检查与超时处理】
        pthread_mutex_lock(&Scan_mutex);
        if (scan.rx_sta == 1) {
            // 收到有效数据，刷新最后通讯时间
            last_valid_recv_time = time(NULL);
            scan.rx_sta = 0; // 清除标志位，等待下一包
        }
        pthread_mutex_unlock(&Scan_mutex);

        // 检测通讯超时
        time_t current_check_time = time(NULL);
        if (current_check_time - last_valid_recv_time >= TIMEOUT_SECONDS) {
            if (scan_stats.commu_timeout == 0) {
                LOG_INFO("scan.c: Communication timeout (%ld seconds)\n",
                        (long)(current_check_time - last_valid_recv_time));
                scan_data.commu_timeout = 1;
                scan_stats.commu_timeout = 1;
            }
        } else {
            scan_stats.commu_timeout = 0;
            scan_data.commu_timeout = 0;
        }

        usleep(20000);  // 20ms周期，发送请求不需要太频繁
    }

    LOG_INFO("scan.c: Scan send thread stopped\n");
    return NULL;
}

/**
 * @brief 创建Scan接收线程和发送线程
 * @return 0-成功，-1-失败
 *
 * 该函数创建两个独立线程：
 * - 接收线程：高频轮询串口，实时解析数据
 * - 发送线程：按20ms周期发送Modbus指令并检查超时
 */
static int Create_Scan_Thread(void)
{
    // 防止重复创建线程
    if (scan_thread_running || scan_send_thread_running) {
        fprintf(stderr, "scan.c: Create_Scan_Thread warning - thread already running\n");
        return -1;
    }

    // 设置线程运行标志
    scan_thread_running = 1;
    scan_send_thread_running = 1;

    // 创建接收线程
    if (pthread_create(&scan_thread_id, NULL, Scan_receive_thread, NULL) != 0) {
        perror("scan.c: Create_Scan_Thread - pthread_create receive thread error");
        scan_thread_running = 0;
        scan_send_thread_running = 0;
        return -1;
    }

    LOG_INFO("scan.c: Scan receive thread created successfully (thread_id=%lu)\n",
           (unsigned long)scan_thread_id);

    // 创建发送线程
    if (pthread_create(&scan_send_thread_id, NULL, Scan_send_thread, NULL) != 0) {
        perror("scan.c: Create_Scan_Thread - pthread_create send thread error");
        scan_thread_running = 0;
        scan_send_thread_running = 0;
        pthread_join(scan_thread_id, NULL);
        scan_thread_id = 0;
        return -1;
    }

    LOG_INFO("scan.c: Scan send thread created successfully (thread_id=%lu)\n",
           (unsigned long)scan_send_thread_id);

    return 0;
}

/**
 * @brief 停止Scan接收线程和发送线程
 * @return 0-成功，-1-失败
 *
 * 该函数停止Scan接收线程和发送线程，并等待两个线程退出。
 */
static int Stop_Scan_Thread(void)
{
    if (!scan_thread_running && !scan_send_thread_running) {
        LOG_INFO("scan.c: Stop_Scan_Thread warning - threads not running\n");
        return -1;
    }

    // 设置停止标志
    scan_thread_running = 0;
    scan_send_thread_running = 0;

    // 等待接收线程退出
    if (scan_thread_id != 0) {
        if (pthread_join(scan_thread_id, NULL) != 0) {
            perror("scan.c: Stop_Scan_Thread - pthread_join receive thread error");
        }
        scan_thread_id = 0;
    }

    // 等待发送线程退出
    if (scan_send_thread_id != 0) {
        if (pthread_join(scan_send_thread_id, NULL) != 0) {
            perror("scan.c: Stop_Scan_Thread - pthread_join send thread error");
        }
        scan_send_thread_id = 0;
    }

    LOG_INFO("scan.c: Scan threads stopped successfully\n");

    return 0;
}






/**
 * @brief 初始化Scan系统
 * @return 0-成功，-1-失败
 *
 * 该函数会按顺序初始化互斥锁、打开串口，并创建接收线程。
 * 如果任一初始化失败，会清理已分配的资源。
 */
int Scan_Init(void)
{
    // 1. 首先初始化互斥锁（在串口打开之前）
    if (init_scan_mutex() != 0) {
        LOG_INFO("scan.c: Scan_Init failed to initialize mutex\n");
        return -1;
    }

    // 2. 打开串口
    Open_Set_Serial_4852();
    if (scan_serial_fd < 0) {
        LOG_INFO("scan.c: Scan_Init failed to open serial port\n");
        destroy_scan_mutex();
        return -1;
    }

    // 3. 创建线程处理串口通信
    if (Create_Scan_Thread() != 0) {
        LOG_INFO( "scan.c: Scan_Init failed to create Scan thread\n");
        Close_4851_Serial();
        destroy_scan_mutex();
        return -1;
    }

    LOG_INFO("scan.c: Scan system initialized successfully (fd=%d)\n", scan_serial_fd);

    return 0;
}

/**
 * @brief 关闭Scan系统并释放资源
 *
 * 该函数会停止接收线程和发送线程、关闭串口文件描述符，并销毁互斥锁。
 */
int Scan_Close(void)
{
    // 1. 停止Scan接收线程和发送线程
    if (scan_thread_running || scan_send_thread_running) {
        Stop_Scan_Thread();
    }

    // 2. 关闭串口
    Close_4851_Serial();

    // 3. 销毁互斥锁
    destroy_scan_mutex();

    LOG_INFO("scan.c: Scan system deinitialized\n");

    return 0;
}


/**
 * @brief 获取扫码数据
 * @return scan_data_t - 扫码数据结构体
 *
 * 该函数通过互斥锁保护获取扫码数据。
 */
 void Get_Scan_Data(scan_data_t *data)
{
    pthread_mutex_lock(&Scan_mutex);
    *data = scan_data;
//    scan_data.scan_flag = 0;  // 清除标志位
    pthread_mutex_unlock(&Scan_mutex);

}

/**
 * @brief Scan数据测试函数（用于调试）
 *
 * 该函数初始化Scan系统并持续打印扫码状态数据。
 */
void scan_main_test(void)
//void main(void)
{
    scan_data_t scan_data;
    int ret;

    LOG_INFO("scan.c: ===== Scan Data Test Start =====\n");

    // 初始化Scan系统
    ret = Scan_Init();
    if (ret != 0) {
        fprintf(stderr, "scan.c: Main_Scantest - Scan_Init failed\n");
        return;
    }

    // 配置扫码器
    //Scan_Config();
    printf("scan.c: Reading scan data...\n");
    printf("Property | X | Y | Z | Flag | Timeout\n");
    printf("---------|---|---|---|------|--------\n");

    time_t last_print_time = time(NULL);
    int frame_count = 0;

    // 持续读取并打印扫码数据
    while (1) {
        Get_Scan_Data(&scan_data);
        if (scan_data.scan_flag) {
            frame_count++;
            printf("%d | %d | %d | %d | %d | %s\n",
                   scan_data.property,
                   scan_data.x,
                   scan_data.y,
                   scan_data.z,
                   scan_data.scan_flag,
                   scan_data.commu_timeout ? "YES" : "NO");
        }

        // 每秒统计打印一次
        time_t current_time = time(NULL);
        if (current_time != last_print_time) {
            printf("scan.c: [Stats] %d frames in last second | Total: %lu frames, %lu CRC errors, %lu parse errors | Commu Timeout: %s\n",
                   frame_count, scan_stats.total_frames, scan_stats.crc_errors,
                   scan_stats.parse_errors, scan_stats.commu_timeout ? "YES" : "NO");
            frame_count = 0;
            last_print_time = current_time;
        }

        usleep(500000); // 500ms
    }

    // 清理资源（实际上不会执行到这里，因为上面是无限循环）
    Scan_Close();
}