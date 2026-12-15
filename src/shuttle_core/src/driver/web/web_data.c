/**
 * @file web_data.c
 * @brief Web控制通信模块 - 通过TCP Socket与Web端进行双向通信
 *
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <pthread.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <sys/types.h>
#include <sys/time.h>
#include <errno.h>

#include "../../common/typestr.h"
#include "web_data.h"
#include "../sensor/scan.h"
#include "../can/can_drive.h"
#include "../../app/task.h"
#include "../../common/log.h"

/* ==================== 配置宏定义 ==================== */

static int Send_Status_To_App(void);

// TCP服务端配置
#define WEB_CONTROL_PORT 5000
#define MAX_CONNECTIONS 5
#define BUFFER_SIZE 512
#define MAGIC_NUMBER 0xAA55
#define WEBCTL_SIZE 35       // WebCtl结构体大小

// 超时配置
#define TCP_RECV_TIMEOUT_SEC 2         // TCP接收超时时间(秒)
#define STATUS_REPORT_INTERVAL_US 50000  // 状态上报间隔(微秒) - 50ms
#define CLIENT_THREAD_SLEEP_US 10000   // 客户端线程休眠时间(微秒) - 10ms

/* ==================== 模块内部状态 ==================== */

// TCP服务端文件描述符
static int g_web_control_fd = -1;

// 线程句柄和运行标志
static pthread_t g_web_control_thread_id = 0;
static pthread_t g_web_status_thread_id = 0;
static volatile int g_web_control_running = 0;
static volatile int g_web_status_running = 0;

// 客户端连接管理
static int g_client_fd = -1;
static pthread_mutex_t g_client_mutex = PTHREAD_MUTEX_INITIALIZER;

// Web控制数据互斥锁
static pthread_mutex_t g_web_mutex = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t show_data_mutex = PTHREAD_MUTEX_INITIALIZER;

//全局变量声明
static WebFlag WebCtl;
static unsigned char show_data[SHOW_DATA_SIZE];


/**
 * @brief 解析WebCtl二进制数据并更新全局变量
 * @param data 接收到的WebCtl二进制数据
 *
*/
static void Process_Webctl_Data(const unsigned char *data) {
	if (pthread_mutex_lock(&g_web_mutex) != 0) {
		fprintf(stderr, "[web_data] Failed to lock web_mutex\n");
		return ;
	}
	// 按照WebCtl结构体顺序解析
	WebCtl.stop = data[0];          // 急停
	WebCtl.mode = data[1];          // 模式
	WebCtl.activate = data[2];      // 激活
	WebCtl.reset = data[3];         // 复位
	WebCtl.Sforward = data[4];      // 前
	WebCtl.Sback = data[5];         // 后
	WebCtl.Cleft = data[6];         // 左
	WebCtl.Cright = data[7];        // 右
	WebCtl.straight = data[8];      // 直行
	WebCtl.cross = data[9];         // 横行
	WebCtl.up = data[10];           // 举起
	WebCtl.location = data[11];     // 定位
	WebCtl.leftup = data[12];       // 左拨叉上
	WebCtl.leftdown = data[13];     // 左拨叉下
	WebCtl.rightup = data[14];      // 右拨叉上
	WebCtl.rightdown = data[15];    // 右拨叉下
	WebCtl.lever_init = data[16];  // 拨叉初始化
	WebCtl.tleft = data[17];       // 伸叉左
	WebCtl.tright = data[18];      // 伸叉右
	WebCtl.telescope_init = data[19]; // 伸叉初始化
	WebCtl.server = data[20];       // TCP-Server
	WebCtl.client = data[21];       // TCP-Client
	WebCtl.udp = data[22];         // UDP
	// WebCtl.web_mode = data[23];     // 实际模式(辅助)
	// WebCtl.web_stop = data[24];     // 实际急停(辅助)

	// 接收FlashInfo参数修改标志位（Python发送的第26字节，data[25]）
	// 用于通知C端从config.json重新加载参数
	RamData.web_para_change = data[25];
    if (RamData.web_para_change == 47) RssiCancelSample();
	WebCtl.run_all_map = data[26];

	// 打印接收到的数据和修改标志
	//LOG_INFO("[web_data] Received WebCtl: stop=%d, mode=%d, activate=%d, web_para_change=%d, run_all_map=%d\n",WebCtl.stop, WebCtl.mode, WebCtl.activate, RamData.web_para_change, WebCtl.run_all_map);
    //mytestmytest
	// LOG_INFO("WebCtl.Sforward=%d WebCtl.Sback=%d WebCtl.Cleft=%d WebCtl.Cright=%d",WebCtl.Sforward,WebCtl.Sback,WebCtl.Cleft,WebCtl.Cright);
	// 急停处理
	if (WebCtl.stop == 1) 
	{
		WebCtl.activate = 0;
		show_data[31] = 0;
	}
	pthread_mutex_unlock(&g_web_mutex);

	// 立即发送状态更新
	Send_Status_To_App();
}

/**
 * @brief 检查数据包魔数
 * @param buffer 数据缓冲区
 * @param offset 当前偏移量
 * @param buffer_size 缓冲区大小
 * @return 魔数索引,未找到返回-1
 */
static int Find_Magic_Number(const unsigned char *buffer, int offset, int buffer_size) {
	for (int i = offset; i < buffer_size - 1; i++) {
		unsigned short magic = buffer[i] | (buffer[i+1] << 8);
		if (magic == MAGIC_NUMBER) {
			return i;
		}
	}
	return -1;
}

/* ==================== TCP通信模块 ==================== */

/**
 * @brief 设置TCP套接字选项
 * @param sock_fd 套接字文件描述符
 * @return 0-成功, -1-失败
 *
 * 设置地址重用和接收超时
 */
static int Set_Socket_Options(int sock_fd) {
	int opt = 1;

	// 设置地址重用
	if (setsockopt(sock_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt)) < 0) {
		perror("[web_data] Failed to set SO_REUSEADDR");
		return -1;
	}

	// 设置接收超时
	struct timeval timeout;
	timeout.tv_sec = TCP_RECV_TIMEOUT_SEC;
	timeout.tv_usec = 0;
	if (setsockopt(sock_fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) < 0) {
		perror("[web_data] Failed to set SO_RCVTIMEO");
		return -1;
	}

	return 0;
}

/**
 * @brief 创建TCP服务端套接字
 * @return 成功返回socket文件描述符,失败返回-1
 */
static int Create_Tcp_Server_Socket(void) {
	int sock_fd = socket(AF_INET, SOCK_STREAM, 0);
	if (sock_fd < 0) {
		perror("[web_data] Failed to create TCP socket");
		return -1;
	}

	// 设置套接字选项
	if (Set_Socket_Options(sock_fd) != 0) {
		close(sock_fd);
		return -1;
	}

	// 绑定地址
	struct sockaddr_in server_addr;
	memset(&server_addr, 0, sizeof(server_addr));
	server_addr.sin_family = AF_INET;
	server_addr.sin_addr.s_addr = htonl(INADDR_ANY);
	server_addr.sin_port = htons(WEB_CONTROL_PORT);

	if (bind(sock_fd, (struct sockaddr *)&server_addr, sizeof(server_addr)) < 0) {
		perror("[web_data] Failed to bind TCP socket");
		close(sock_fd);
		return -1;
	}

	// 开始监听
	if (listen(sock_fd, MAX_CONNECTIONS) < 0) {
		perror("[web_data] Failed to listen on TCP socket");
		close(sock_fd);
		return -1;
	}

	LOG_INFO("[web_data] TCP server listening on port %d\n", WEB_CONTROL_PORT);
	return sock_fd;
}

/**
 * @brief Web控制客户端处理线程
 * @param arg 客户端套接字文件描述符的指针
 * @return NULL
 *
 * 接收客户端数据并解析
 */
static void *Web_Control_Client_Thread(void *arg) {
	int sock_fd = *((int *)arg);
	free(arg);

	// 保存客户端连接
	pthread_mutex_lock(&g_client_mutex);
	if (g_client_fd >= 0) {
		close(g_client_fd);  // 关闭旧连接
	}
	g_client_fd = sock_fd;
	pthread_mutex_unlock(&g_client_mutex);

	unsigned char buffer[BUFFER_SIZE];
	int offset = 0;
	fd_set read_fds;
	struct timeval timeout;

	LOG_INFO("[web_data] Web control client connected (fd=%d)\n", sock_fd);

	while (g_web_control_running) {
		FD_ZERO(&read_fds);
		pthread_mutex_lock(&g_client_mutex);
		int current_fd = g_client_fd;
		pthread_mutex_unlock(&g_client_mutex);

		if (current_fd < 0) {
			break;  // 连接已关闭
		}

		FD_SET(current_fd, &read_fds);
		timeout.tv_sec = 0;
		timeout.tv_usec = 100000;  // 100ms超时

		int ret = select(current_fd + 1, &read_fds, NULL, NULL, &timeout);
		if (ret < 0) {
			perror("[web_data] select() error in client thread");
			break;
		}

		if (FD_ISSET(current_fd, &read_fds)) {
			ssize_t recv_len = recv(current_fd, buffer + offset, BUFFER_SIZE - offset, 0);

			if (recv_len <= 0) {
				LOG_INFO("[web_data] Web control client disconnected\n");
				break;
			}

			offset += recv_len;

			// 解析数据包: 魔数(2字节) + 长度(2字节) + WebCtl数据(34字节)
			while (offset >= 4) {
				// 检查魔数(使用小端序)
				unsigned short magic = buffer[0] | (buffer[1] << 8);
				if (magic != MAGIC_NUMBER) 
				{
					LOG_INFO("[web_data] Invalid magic number: 0x%04X\n", magic);

					// 尝试查找下一个魔数
					int found_index = Find_Magic_Number(buffer, 1, offset);
					if (found_index > 0) {
						memmove(buffer, buffer + found_index, offset - found_index);
						offset -= found_index;
					} else {
						offset = 0;  // 清空缓冲区
					}
					continue;
				}

				// 获取数据长度(使用小端序)
				unsigned short length = buffer[2] | (buffer[3] << 8);
				unsigned short total_len = 4 + length;  // 头部4字节 + 数据长度

				if (offset < total_len) 
				{
					// 数据不完整,等待更多数据
					break;
				}

				// 处理数据
				if (length == 0) {
					// 心跳包(只有4字节头部)
					//LOG_INFO("[web_data] Received heartbeat packet\n");
				} else if (length >= WEBCTL_SIZE) {
					// 提取WebCtl数据(跳过4字节头部)
					Process_Webctl_Data(buffer + 4);
				} else {
					LOG_INFO("[web_data] Invalid data length: %d\n", length);
				}

				// 移除已处理的数据
				if (offset > total_len) {
					memmove(buffer, buffer + total_len, offset - total_len);
				}
				offset -= total_len;
			}
		}

		usleep(CLIENT_THREAD_SLEEP_US);
	}

	close(sock_fd);

	// 清除客户端连接
	pthread_mutex_lock(&g_client_mutex);
	if (g_client_fd == sock_fd) {
		g_client_fd = -1;
	}
	pthread_mutex_unlock(&g_client_mutex);

	LOG_INFO("[web_data] Web control client thread exited\n");
	return NULL;
}

/**
 * @brief Web控制服务端线程
 * @param arg 未使用
 * @return NULL
 *
 * 监听TCP连接并为每个客户端创建处理线程
 */
static void *Web_Control_Server_Thread(void *arg) {
	(void)arg;

	struct sockaddr_in client_addr;
	socklen_t client_len;

	while (g_web_control_running) {
		client_len = sizeof(client_addr);
		int client_fd = accept(g_web_control_fd, (struct sockaddr *)&client_addr, &client_len);

		if (client_fd < 0) {
			if (g_web_control_running) {
				// 只打印非"资源暂时不可用"的错误
				if (errno != EAGAIN && errno != EWOULDBLOCK) {
					perror("[web_data] accept() error");
				}
			}
			continue;
		}

		LOG_INFO("[web_data] Accepted connection from %s:%d\n",
			   inet_ntoa(client_addr.sin_addr),
			   ntohs(client_addr.sin_port));

		// 创建客户端线程
		int *client_fd_ptr = (int *)malloc(sizeof(int));
		if (!client_fd_ptr) {
			perror("[web_data] malloc() failed");
			close(client_fd);
			continue;
		}
		*client_fd_ptr = client_fd;

		pthread_t tid;
		if (pthread_create(&tid, NULL, Web_Control_Client_Thread, client_fd_ptr) != 0) {
			perror("[web_data] Failed to create client thread");
			free(client_fd_ptr);
			close(client_fd);
			continue;
		}

		pthread_detach(tid);
	}

	return NULL;
}

/* ==================== 状态上报模块 ==================== */



/**
 * @brief 发送状态数据到app.py
 * @return 0-成功, -1-失败
 */
static int Send_Status_To_App(void) {
	int ret = -1;
	int current_client_fd;

	pthread_mutex_lock(&g_client_mutex);
	current_client_fd = g_client_fd;
	pthread_mutex_unlock(&g_client_mutex);

	if (current_client_fd < 0) {
		return -1;  // 无连接
	}

	// 更新show_data
	// Update_Show_Data();

	// 准备数据包
	unsigned char packet[4 + SHOW_DATA_SIZE];
	packet[0] = 0x55;                      // 魔数低字节
	packet[1] = 0xAA;                      // 魔数高字节(0xAA55)
	packet[2] = SHOW_DATA_SIZE & 0xFF;     // 长度低字节
	packet[3] = (SHOW_DATA_SIZE >> 8) & 0xFF; // 长度高字节

	// 复制show_data
	pthread_mutex_lock(&show_data_mutex);
	memcpy(packet + 4, show_data, SHOW_DATA_SIZE);
	pthread_mutex_unlock(&show_data_mutex);
    
//    LOG_INFO("to-py-show_data[60]=%d,show_data[61]=%d\n",show_data[60],show_data[61]);

 // ========== 添加调试日志 ==========
    // LOG_INFO("发送数据到 Python: show_data[110]=%d, show_data[111]=%d, show_data[112]=%d, show_data[113]=%d\n",show_data[110], show_data[111], show_data[112], show_data[113]);

	// 发送数据
	ssize_t sent = send(current_client_fd, packet, sizeof(packet), MSG_NOSIGNAL);
	if (sent == sizeof(packet)) {
		ret = 0;
		// LOG_INFO("[web_data] ✓ 成功发送 %zd 字节到 Python,show_data[49]=%d\n", sent, show_data[49]);
	} else {
		perror("[web_data] Failed to send status data");
		// 发送失败,关闭连接
		pthread_mutex_lock(&g_client_mutex);
		if (g_client_fd == current_client_fd) {
			close(g_client_fd);
			g_client_fd = -1;
		}
		pthread_mutex_unlock(&g_client_mutex);
	}
    

	return ret;
}

/**
 * @brief 状态上报线程
 * @param arg 未使用
 * @return NULL
 *
 * 周期性发送show_data给app.py
 */
static void *Web_Status_Thread(void *arg) {
	(void)arg;

	LOG_INFO("[web_data] Status report thread started\n");

	while (g_web_status_running) {
		Send_Status_To_App();
		usleep(STATUS_REPORT_INTERVAL_US);
	}

	LOG_INFO("[web_data] Status report thread stopped\n");
	return NULL;
}

/* ==================== 线程控制 ==================== */

/**
 * @brief 创建Web控制服务端线程
 * @return 0-成功, -1-失败
 */
static int Create_Web_Control_Thread(void) {
	// 防止重复创建线程
	if (g_web_control_running) {
		fprintf(stderr, "[web_data] Web control thread already running\n");
		return -1;
	}

	g_web_control_running = 1;

	if (pthread_create(&g_web_control_thread_id, NULL, Web_Control_Server_Thread, NULL) != 0) {
		perror("[web_data] Failed to create web control thread");
		g_web_control_running = 0;
		return -1;
	}

	LOG_INFO("[web_data] Web control thread created (id=%lu)\n",
		   (unsigned long)g_web_control_thread_id);
	return 0;
}

/**
 * @brief 创建状态上报线程
 * @return 0-成功, -1-失败
 */
static int Create_Web_Status_Thread(void) {
	// 防止重复创建线程
	if (g_web_status_running) {
		fprintf(stderr, "[web_data] Web status thread already running\n");
		return -1;
	}

	g_web_status_running = 1;

	if (pthread_create(&g_web_status_thread_id, NULL, Web_Status_Thread, NULL) != 0) {
		perror("[web_data] Failed to create web status thread");
		g_web_status_running = 0;
		return -1;
	}

	LOG_INFO("[web_data] Web status thread created (id=%lu)\n",
		   (unsigned long)g_web_status_thread_id);
	return 0;
}

/**
 * @brief 停止Web控制服务端线程
 * @return 0-成功, -1-失败
 */
static int Stop_Web_Control_Thread(void) {
	if (g_web_control_thread_id == 0) {
		fprintf(stderr, "[web_data] Web control thread not running\n");
		return -1;
	}

	g_web_control_running = 0;

	if (pthread_join(g_web_control_thread_id, NULL) != 0) {
		perror("[web_data] Failed to join web control thread");
		return -1;
	}

	g_web_control_thread_id = 0;
	LOG_INFO("[web_data] Web control thread stopped\n");
	return 0;
}

/**
 * @brief 停止状态上报线程
 * @return 0-成功, -1-失败
 */
static int Stop_Web_Status_Thread(void) {
	if (g_web_status_thread_id == 0) {
		fprintf(stderr, "[web_data] Web status thread not running\n");
		return -1;
	}

	g_web_status_running = 0;

	if (pthread_join(g_web_status_thread_id, NULL) != 0) {
		perror("[web_data] Failed to join web status thread");
		return -1;
	}

	g_web_status_thread_id = 0;
	LOG_INFO("[web_data] Web status thread stopped\n");
	return 0;
}

/* ==================== 对外接口函数 ==================== */

/**
 * @brief 初始化Web控制服务
 * @return 0-成功, -1-失败
 *
 * 功能:
 * - 初始化TCP服务端套接字
 * - 创建Web控制服务端线程
 * - 创建状态上报线程
 *
 * @note 必须在使用Get_Web_Data()之前调用
 */
int Web_Control_Init(void) {
	LOG_INFO("[web_data] ===== Initializing Web control module =====\n");

	// 创建TCP服务端套接字
	g_web_control_fd = Create_Tcp_Server_Socket();
	if (g_web_control_fd < 0) {
		fprintf(stderr, "[web_data] Failed to create TCP server socket\n");
		return -1;
	}

	// 创建Web控制服务端线程
	if (Create_Web_Control_Thread() != 0) {
		fprintf(stderr, "[web_data] Failed to create web control thread\n");
		close(g_web_control_fd);
		g_web_control_fd = -1;
		return -1;
	}

	// 创建状态上报线程
	if (Create_Web_Status_Thread() != 0) {
		fprintf(stderr, "[web_data] Failed to create web status thread\n");
		Stop_Web_Control_Thread();
		close(g_web_control_fd);
		g_web_control_fd = -1;
		return -1;
	}

    WebCtl.stop = 1;

	LOG_INFO("[web_data] Web control module initialized successfully\n");
	return 0;
}

/**
 * @brief 停止Web控制服务
 *
 * 功能:
 * - 停止Web控制服务端线程
 * - 停止状态上报线程
 * - 关闭TCP服务端套接字
 * - 关闭客户端连接
 *
 * @note 程序退出前应调用此函数释放资源
 */
void Web_Control_Stop(void) {
	LOG_INFO("[web_data] ===== Deinitializing Web control module =====\n");

	// 停止状态上报线程
	if (g_web_status_running) {
		Stop_Web_Status_Thread();
	}

	// 设置停止标志
	g_web_control_running = 0;

	// 先关闭TCP服务端套接字，让阻塞在accept()的线程立即返回
	if (g_web_control_fd >= 0) {
		close(g_web_control_fd);
		g_web_control_fd = -1;
		LOG_INFO("[web_data] TCP server socket closed\n");
	}

	// 再等待线程退出（accept()已因fd关闭而返回错误）
	if (g_web_control_thread_id != 0) {
		Stop_Web_Control_Thread();
	}

	// 关闭客户端连接
	pthread_mutex_lock(&g_client_mutex);
	if (g_client_fd >= 0) {
		close(g_client_fd);
		g_client_fd = -1;
		LOG_INFO("[web_data] Client connection closed\n");
	}
	pthread_mutex_unlock(&g_client_mutex);

	LOG_INFO("[web_data] Web control module deinitialized\n");
}

/**
 * @brief 获取Web控制数据(线程安全)
 * @return WebFlag Web控制数据结构体
 *
 * 功能:
 * - 从全局WebCtl中复制当前Web控制数据
 * - 同步location状态到web_location
 * - 使用互斥锁保证线程安全
 */
int Get_Web_Data(WebFlag *data) {

	if (!data) {
		fprintf(stderr, "[web_data] Get_Web_Data: NULL parameter\n");
		return -1;
	}

	if (pthread_mutex_lock(&g_web_mutex) != 0) {
		fprintf(stderr, "[web_data] Failed to lock web_mutex\n");
		return -1;
	}

	// 同步location状态
	if (show_data[32] == 1) {
		WebCtl.web_location = 1;
	} else {
		WebCtl.web_location = 0;
	}

	*data = WebCtl;


	pthread_mutex_unlock(&g_web_mutex);

	return 0;
}

/**
 * @brief 设置Web显示数据
 * @param data 数据指针
 * @param len 数据长度
 */
int Set_Web_Show_Data(unsigned char *data,int len)
{
	// 参数检查
	if (!data) {
		fprintf(stderr, "[web_data] Set_Web_Show_Data: NULL data pointer\n");
		return -1;
	}

	// 检查数据长度
	if (len <= 0) {
		fprintf(stderr, "[web_data] Set_Web_Show_Data: invalid length %d\n", len);
		return -1;
	}

	if (len > SHOW_DATA_SIZE) {
		fprintf(stderr, "[web_data] Set_Web_Show_Data: data length too long (%d > %d)\n",
				len, SHOW_DATA_SIZE);
		return -1;
	}

	// 加锁
	if (pthread_mutex_lock(&show_data_mutex) != 0) {
		fprintf(stderr, "[web_data] Set_Web_Show_Data: failed to lock mutex\n");
		return -1;
	}
	memcpy(show_data, data, len);
	pthread_mutex_unlock(&show_data_mutex);

	//  // ========== 添加调试日志 ==========
    // LOG_INFO("[web_data] ✓ Set_Web_Show_Data 成功：show_data[120]=%d, show_data[121]=%d\n",
    //        show_data[120], show_data[121]);


	return 0;
}


 //测试
 void web_main_test(void)
//  void main(void)
 {
	 Web_Control_Init();
	 while(1);
	 Web_Control_Stop();
 }