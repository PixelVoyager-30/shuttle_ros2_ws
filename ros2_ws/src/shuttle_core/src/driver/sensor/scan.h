#ifndef _SCAN_H
#define _SCAN_H

#include <pthread.h>
#include <stdint.h>

//extern  strflashinfo FlashInfo;

// 功能开关配置（测试车使用索迪龙；盛央现场车改回 1--国彤）
#define SCANTYPE                  0      // 0--索迪龙  1--国彤

// 串口相关宏（测试车扫码接 /dev/ttyS1；盛央现场车改回 "/dev/ttyXRUSB1"）
#define SCAN485ADDR               0x02   // 485通讯地址（索迪龙默认02）
#define SERIAL_4852_DEV           "/dev/ttyS1"  // 测试车4851串口设备路径（现场车为 "/dev/ttyXRUSB1"）

#define Adjust_Distance_From_Map 0
/**
 * @brief 扫码器数据结构体
 * @details 包含收发缓冲区、状态标志、速度/距离记录等核心参数
 */
typedef struct {
    unsigned char rec_buf[30];                  // 接收缓冲区（存储485串口接收的数据）
    unsigned char tx_buf[35];                   // 发送缓冲区（存储待发送到485串口的数据）
    unsigned char tx_len;                       // 发送数据长度
    unsigned char rx_len;                       // 接收数据长度
    unsigned char flag;                         // 扫码标志位 0--扫码失败    1--扫码成功
    unsigned char rx_sta;                       // 接收状态标记（1=接收完成，0=未完成）
    unsigned char ask_times;                    // 查询次数，用于485通讯超时判断
    unsigned char rx_success;                   // 接收成功标志位    0--失败        1--成功
    // 测试/调试用
    unsigned char testcnt;                      // 测试计数
    unsigned char scan_config_tm;               // 扫码器配置计时
    float record_zrun_v;
    float record_hrun_v;
    unsigned short special_distance;
    unsigned char encode_check_flag;
    unsigned char encode_check_state;
    float run_command;
} scan_t;


/**
 * @brief 扫码数据结构体（简化版，用于对外接口）
 */
typedef struct {
    unsigned char property;       // 属性值
    unsigned char x;              // X轴码值
    unsigned char y;              // Y轴码值
    unsigned char z;              // Z轴码值
    unsigned char scan_flag;      // 扫码标志位
    unsigned char commu_timeout;  // 通讯超时标志
    uint32_t valid_sequence;      // 每次提交有效坐标后递增，清扫码数据时不回退
     unsigned char web_buf[8];                   //接收设置的码值
      unsigned char web_buf_change;
} scan_data_t;


#include "../../common/typestr.h"

// 全局变量声明
extern scan_t scan;                 // 扫码器全局实例
extern scan_t scan_new;             // 扫码器新数据实例
extern scan_data_t scan_data;        // 扫码数据（对外接口）
extern int serial_4851_fd;         // 4851串口文件描述符
extern pthread_mutex_t Scan_mutex;   // Scan互斥锁
extern pthread_mutex_t Scan_mutex2;  // Scan互斥锁2

/**
 * @brief 初始化Scan系统
 * @return 0-成功，-1-失败
 *
 * 该函数会按顺序初始化互斥锁、打开串口，并创建接收线程。
 * 如果任一初始化失败，会清理已分配的资源。
 */
int Scan_Init(void);

/**
 * @brief 关闭Scan系统并释放资源
 * @return 0-成功，-1-失败
 *
 * 该函数会停止接收线程、关闭串口文件描述符，并销毁互斥锁。
 */
int Scan_Close(void);

// ==================== 串口配置接口 ====================

/**
 * @brief 打开并配置4851串口
 *
 * 该函数打开串口设备文件并配置串口参数。
 * 如果打开或配置失败，会打印错误信息并退出程序。
 */
void Open_Set_Serial_4851(void);

/**
 * @brief 关闭4851串口
 *
 * 该函数关闭串口文件描述符。
 */
void Close_4851_Serial(void);

// ==================== 数据读写接口 ====================

/**
 * @brief 读取扫码器/认址板数据（通过4851串口发送读指令）
 *
 * 该函数通过4851串口发送Modbus读寄存器指令。
 */
void Scan_Read_Data(void);

/**
 * @brief 向扫码器/认址板写入数据（通过4851串口发送写指令）
 * @param addr 485通讯地址
 * @param data 待写入的数据缓冲区
 * @param dataLen 写入数据长度
 *
 * 该函数通过4851串口发送Modbus写寄存器指令。
 */
void Scan_Write_Data(unsigned char addr, unsigned char *data, unsigned char dataLen);

// ==================== 数据接收接口 ====================

/**
 * @brief 从4851串口接收数据并解析
 *
 * 该函数主动读取串口数据并交给解析逻辑。
 */
void Scan_Receive_Usart_Data(void);

/**
 * @brief 处理接收到的完整扫码数据（含CRC校验、业务逻辑处理）
 *
 * 该函数处理接收到的完整扫码数据。
 */
void Scan_Handle_Received_Data(void);

// ==================== 数据获取接口 ====================

/**
 * @brief 获取扫码数据
 * @return scan_data_t - 扫码数据结构体
 *
 * 该函数通过互斥锁保护获取扫码数据。
 */
void Get_Scan_Data(scan_data_t *data);

/**
 * @brief 清除扫码数据
 *
 * 该函数清除扫码数据结构体中的所有数据。
 */
void Clear_Scan_Data(void);

// ==================== 设备配置接口 ====================

/**
 * @brief 配置索迪龙扫码器参数（地址2，记录保持时间2s）
 *
 * 该函数通过Modbus写多个寄存器指令配置扫码器的工作参数。
 * 仅需在初始化时调用一次。
 */
void Scan_Config(void);



// ==================== 调试/测试接口 ====================

/**
 * @brief Scan数据测试函数（用于调试）
 *
 * 该函数初始化Scan系统并持续打印扫码状态数据。
 */
void scan_main_test(void);
#endif  // _SCAN_H