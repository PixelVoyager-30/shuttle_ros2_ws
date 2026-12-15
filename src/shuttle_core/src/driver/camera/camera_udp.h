/**
 * @file camera_udp.h
 * @brief 避障索引模块头文件
 *
 * 通过 UDP 与距离传感器（192.168.2.83 / 192.168.2.84）通信，
 * 获取前/后避障索引值。
 *
 * 线程安全：所有对外接口均使用 pthread_mutex 保护共享数据。
 */

#ifndef __camera_UDP_H__
#define __camera_UDP_H__

/* ==================== 对外接口函数 ==================== */

/**
 * @brief 初始化避障索引UDP模块
 * @return 0-成功, -1-失败
 *
 * 功能:
 * - 创建 UDP 通信线程
 * - 自动与前后距离传感器建立连接
 * - 自动开始接收避障索引数据
 *
 * @note 必须在使用 Get/Change 函数之前调用
 */
int camera_udp_init(void);

/**
 * @brief 关闭避障索引UDP模块，释放资源
 *
 * 功能:
 * - 停止 UDP 通信线程
 * - 关闭 socket 描述符
 * - 销毁互斥锁
 *
 * @note 程序退出前应调用此函数释放资源
 */
void camera_udp_close(void);

/**
 * @brief 获取前避障索引（线程安全）
 * @return 前避障索引值，-1表示未收到有效数据
 */
int camera_get_front_index(void);

/**
 * @brief 获取后避障索引（线程安全）
 * @return 后避障索引值，-1表示未收到有效数据
 */
int camera_get_back_index(void);

/**
 * @brief 切换前避障索引（线程安全）
 * @param index_num 目标索引（1 或 2）
 */
void camera_change_front_index(int index_num);

/**
 * @brief 切换后避障索引（线程安全）
 * @param index_num 目标索引（1 或 2）
 */
void camera_change_back_index(int index_num);




#endif // __camera_UDP_H__