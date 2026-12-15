#ifndef _4852_UART_H
#define _4852_UART_H


/**
 * @brief 光电数据结构体
 */
typedef struct
{
    unsigned char Front_thing;
    unsigned char Back_thing;
    unsigned char CrossLeft;
    unsigned char CrossRight;
    unsigned char StraightPostion1;
    unsigned char StraightPostion2;
    unsigned char Hole_math_X;
    unsigned char Hole_math_Y;
    unsigned char Rise_F_D;
    unsigned char Rise_F_M ;      // 前顶升中限位  JackMidLimit
    unsigned char commu_timeout;

    // GD 新协议新增字段
    unsigned char ElevatorFront;     // 前方提升机到位检测
    unsigned char ElevatorBack;      // 后方提升机到位检测
    unsigned char EmergStop;         // 外部急停
    unsigned char ExPowerDetect;     // 外部电源检测
}IO_rec_data_t;

// 测试车 IO 板接 /dev/ttyXRUSB1；盛央现场车改回 "/dev/ttyXRUSB2"
#define SERIAL_4853_DEV          "/dev/ttyXRUSB1" // 测试车 IO 串口设备路径（现场车为 "/dev/ttyXRUSB2"）


/**
 * @brief 初始化IO系统
 * @return 0-成功，-1-失败
 *
 * 该函数初始化互斥锁、打开串口，并创建接收线程。
 */
int IO_Init(void);

/**
 * @brief 关闭IO系统并释放资源
 *
 * 该函数停止接收线程、关闭串口、销毁互斥锁。
 */
void IO_Close(void);

/**
 * @brief 获取IO状态（通过指针参数返回数据）
 * @param data - 输出参数，用于存储IO数据
 * @return 0-成功，-1-失败
 *
 * 该函数通过指针参数返回IO数据，避免返回值带来的性能损耗。
 */
int Get_IO_Data(IO_rec_data_t *data);



#endif
