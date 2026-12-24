/**
 * @file get_obstacle_dis.h
 * @brief 障碍物距离检测模块头文件
 *
 * 基于 ARM UDP 协议 (arm_udp.md):
 * - RESULT_UPDATE   : 获取避障距离值
 * - GET_ZONE_INDEX  : 获取当前区域索引
 * - SWITCH_ZONE:<id>: 切换区域索引
 *
 * 服务端端口: ov_v=14981(前), ov_v_1=14982(后), ov_v_2=14983(左), ov_v_3=14984(右)
 * 当前测试车双相机环境默认启用: ov_v_1=14982(后避障), ov_v_3=14984(右避障)
 */

#ifndef _GET_DISTANCE_H
#define _GET_DISTANCE_H

#include <pthread.h>

// ==================== 数据结构定义 ====================

/**
 * @brief 障碍物距离数据结构体
 */
typedef struct {
	int cx;              // 障碍物中心X坐标
	int cy;              // 障碍物中心Y坐标
	int cz;              // 障碍物中心Z坐标
	int width;           // 障碍物宽度
	int min_distance;    // 最近距离: cx - width/2 (多个box数据的最小值)
	char io_result;      // IO结果值: 1-减速, 2-急停
	char valid;          // 数据有效性: 1-有效, 0-无效
} distance_data_t;
 

// 服务端端口（对齐实际避障相机配置 14981~14984；测试车默认启用后 14982 与右 14984）
#define UDP_PORT_FRONT          14981  // ov_v   (前避障)
#define UDP_PORT_BACK           14982  // ov_v_1 (后避障)
#define UDP_PORT_LEFT           14983  // ov_v_2 (左避障)
#define UDP_PORT_RIGHT          14984  // ov_v_3 (右避障)

// ==================== 配置宏定义 ====================

// 滤波器配置
#define FILTER_WINDOW_SIZE 5  // 滑动平均滤波窗口大小

// ==================== 对外接口函数 ====================

/**
 * @brief 初始化障碍物距离检测模块
 * @return 0-成功, -1-失败
 */
int Init_Udp_Socket(void);

/**
 * @brief 关闭障碍物距离检测模块,释放资源
 */
void Close_Udp_Socket(void);

/**
 * @brief 暂停 UDP 请求（ov_v 等服务重启时调用，避免误报超时）
 */
void Pause_Udp_Request(void);

/**
 * @brief 恢复 UDP 请求
 */
void Resume_Udp_Request(void);

/**
 * @brief 切换避障服务到索引1
 * @param port 目标端口（如后避障 UDP_PORT_BACK=14982）
 * @return 0-成功, -1-失败
 */
int Switch_To_Zone1(int port);

/**
 * @brief 切换避障服务到索引2
 * @param port 目标端口（如后避障 UDP_PORT_BACK=14982）
 * @return 0-成功, -1-失败
 */
int Switch_To_Zone2(int port);

/**
 * @brief 获取当前区域索引
 * @param port 查询端口 (14981~14984)
 * @return 索引值, 失败返回 -1
 */
int Get_Zone_Index(int port);

/**
 * @brief 获取障碍物距离数据(线程安全)
 * @param data 输出参数,存储距离数据
 */
void Get_Distance_Data(distance_data_t *data);

// ==================== 测试函数 ====================

int Main_Get_Distance(void);

#endif // _GET_DISTANCE_H
