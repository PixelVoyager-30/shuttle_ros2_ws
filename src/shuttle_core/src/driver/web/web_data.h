
#ifndef __WEB_DATA_H__
#define __WEB_DATA_H__

#include <pthread.h>

#define SHOW_DATA_SIZE 254   // show_data数组大小

/**
 * @brief Web控制标志结构体
 *
 * 包含所有Web端控制的命令和状态标志
 */
typedef struct {
	unsigned char stop;         // 急停标志 1-急停 0-正常
	unsigned char mode;         // 模式切换 1-自动 0-手动
	unsigned char activate;     // 激活标志 1-激活 0-未激活
	unsigned char reset;        // 复位标志 1-复位 0-未复位
	unsigned char Sforward;     // 前进
	unsigned char Sback;        // 后退
	unsigned char Cleft;        // 左转
	unsigned char Cright;       // 右转
	unsigned char straight;     // 直行
	unsigned char cross;        // 横行
	unsigned char up;           // 举起
	unsigned char location;     // 定位

	unsigned char leftup;       // 左拨杆上
	unsigned char leftdown;     // 左拨杆下
	unsigned char rightup;      // 右拨杆上
	unsigned char rightdown;    // 右拨杆下
	unsigned char lever_init;   // 拨杆初始化

	unsigned char tleft;        // 伸缩叉左
	unsigned char tright;       // 伸缩叉右
	unsigned char telescope_init; // 伸缩叉初始化

	unsigned char web_activate;  // Web激活
	unsigned char web_stop;     // Web急停 0-无急停
	unsigned char web_mode;      // Web模式 0-手动 1-自动
	unsigned char web_reset;     // Web复位
	unsigned char web_location;  // Web定位
	unsigned char web_lever_init; // Web拨杆初始化
	unsigned char web_telescope_init; // Web伸缩叉初始化
	unsigned char server;        // TCP-Server
	unsigned char client;        // TCP-Client
	unsigned char udp;           // UDP
	unsigned char run_all_map;
} WebFlag;

/* ==================== 对外接口函数 ==================== */

/**
 * @brief 初始化Web控制服务
 * @return 0-成功, -1-失败
 *
 * 功能:
 * - 初始化TCP服务端套接字
 * - 创建Web控制服务端线程(监听客户端连接)
 * - 创建状态上报线程(周期性发送状态给Web端)
 * - 启动TCP服务端监听端口5000
 */
int Web_Control_Init(void);

/**
 * @brief 停止Web控制服务
 *
 * 功能:
 * - 停止Web控制服务端线程
 * - 停止状态上报线程
 * - 关闭TCP服务端套接字
 */
void Web_Control_Stop(void);

/**
 * @brief 获取Web控制数据
 *
 * @note 调用此函数获取Web端发送的最新控制命令
 */
int Get_Web_Data(WebFlag *data);

int Set_Web_Show_Data(unsigned char *data,int len);

#endif // __WEB_DATA_H__
