
/**
 * @file get_obstacle_dis.c
 * @brief 障碍物距离检测模块 - 通过UDP获取障碍物距离数据
 *
 * 基于 ARM UDP 协议 (arm_udp.md):
 * - RESULT_UPDATE    : 获取避障距离值 (JSON)
 * - GET_ZONE_INDEX   : 获取当前区域索引 (CurrentZoneIndex:N)
 * - SWITCH_ZONE:<id> : 切换区域索引 (SetZoneIndex SUCCESS/FAILED)
 *
 * 服务端端口: ov_v=14981(前), ov_v_1=14982(后), ov_v_2=14983(左), ov_v_3=14984(右)
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <errno.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <fcntl.h>
#include <sys/time.h>
#include "get_obstacle_dis.h"
#include "../../app/obstacle_avoidance.h"
#include "../../common/typestr.h"
#include "../../common/log.h"

// ==================== 配置宏定义 ====================

// UDP 服务器地址
#define UDP_SERVER_IP           "127.0.0.1"



// 缓冲区大小 (协议规定最大1024)
#define BUFFER_SIZE             1024

// 请求命令
#define REQUEST_MSG             "RESULT_UPDATE"
#define REQUEST_GET_ZONE        "GET_ZONE_INDEX"
#define REQUEST_SWITCH_ZONE_FMT "SWITCH_ZONE:%d"

// 响应标识
#define RESP_ZONE_PREFIX        "CurrentZoneIndex:"
#define RESP_SWITCH_SUCCESS     "SetZoneIndex SUCCESS"

// 超时配置（本机 loopback UDP 正常响应为毫秒级，缩短超时防止相机异常时长时间盲跑）
#define UDP_RECV_TIMEOUT_MS     500     // UDP接收超时(毫秒)
#define UDP_REQUEST_INTERVAL_US 10000   // 请求间隔(微秒) - 10ms
#define UDP_CMD_TIMEOUT_MS      1000    // 命令超时(毫秒) - 用于切换/查询

// ==================== 模块内部状态 ====================

// 全局距离数据和互斥锁
static distance_data_t g_data = {0, 0, 0, 0, 0, 0, 0};
static pthread_mutex_t distance_mutex = PTHREAD_MUTEX_INITIALIZER;

// UDP套接字文件描述符
static int g_udp_socket_fd = -1;

// 暂停标志：ov_v 等服务重启期间暂停 UDP 请求
static volatile int g_udp_paused = 0;

// 滤波器缓存
static int g_cx_filter_window[FILTER_WINDOW_SIZE] = {0};
static int g_width_filter_window[FILTER_WINDOW_SIZE] = {0};
static int g_filter_index = 0;
static int g_filter_filled = 0;

// ==================== 滤波器模块 ====================

/**
 * @brief 对cx值进行滑动平均滤波
 */
static int Filter_Cx_Value(int raw_cx) {
	g_cx_filter_window[g_filter_index] = raw_cx;
	g_filter_index = (g_filter_index + 1) % FILTER_WINDOW_SIZE;

	if (g_filter_filled < FILTER_WINDOW_SIZE) {
		g_filter_filled++;
	}

	long sum = 0;
	int count = (g_filter_filled < FILTER_WINDOW_SIZE) ? g_filter_filled : FILTER_WINDOW_SIZE;
	for (int i = 0; i < count; i++) {
		sum += g_cx_filter_window[i];
	}

	return (int)(sum / count);
}

/**
 * @brief 对width值进行滑动平均滤波
 */
static int Filter_Width_Value(int raw_width) {
	g_width_filter_window[g_filter_index] = raw_width;

	long sum = 0;
	int count = (g_filter_filled < FILTER_WINDOW_SIZE) ? g_filter_filled : FILTER_WINDOW_SIZE;
	for (int i = 0; i < count; i++) {
		sum += g_width_filter_window[i];
	}

	return (int)(sum / count);
}

// ==================== JSON解析模块 ====================

/**
 * @brief 解析JSON中的io_result字段
 */
static int Parse_Io_Result(const char *io_result_start, distance_data_t *data) {
	int io_val;
	if (sscanf(io_result_start, "\"io_result\":%d", &io_val) == 1) {
		data->io_result = (char)io_val;
		return 0;
	}
	return -1;
}

/**
 * @brief 解析单个box对象 (增加 depth/height 字段兼容)
 */
static int Parse_Single_Box(const char *box_start, int *cx, int *cy, int *cz, int *width) {
	const char *cy_ptr    = strstr(box_start, "\"cy\"");
	const char *cz_ptr    = strstr(box_start, "\"cz\"");
	const char *width_ptr = strstr(box_start, "\"width\"");

	if (!cy_ptr || !cz_ptr || !width_ptr) {
		return -1;
	}

	if (sscanf(box_start, "\"cx\":%d", cx) != 1) {
		return -1;
	}
	if (sscanf(cy_ptr, "\"cy\":%d", cy) != 1) {
		return -1;
	}
	if (sscanf(cz_ptr, "\"cz\":%d", cz) != 1) {
		return -1;
	}
	if (sscanf(width_ptr, "\"width\":%d", width) != 1) {
		return -1;
	}

	return 0;
}

/**
 * @brief 从boxes数组中提取距离最近的box
 *
 * 解析格式: {"result_time":"...", "io_result":N, "boxes":[{...},...]}
 * boxes 为空数组 [] 时 valid=0 (无障碍物)
 */
static void Parse_Json_Boxes(const char *json_str, distance_data_t *data) {
	if (!json_str || !data) {
		fprintf(stderr, "[get_obstacle_dis] ParseJsonBoxes: NULL parameter\n");
		return;
	}

	memset(data, 0, sizeof(distance_data_t));

	// 解析 io_result
	const char *io_result_start = strstr(json_str, "\"io_result\"");
	if (io_result_start) {
		Parse_Io_Result(io_result_start, data);
	}

	// 查找 boxes 数组
	const char *boxes_start = strstr(json_str, "\"boxes\"");
	if (!boxes_start) {
		return;
	}

	const char *array_start = strchr(boxes_start, '[');
	if (!array_start) {
		return;
	}

	// 检查 boxes 是否为空数组 [] (无检测结果)
	const char *array_end = strchr(array_start, ']');
	if (!array_end) {
		return;
	}

	// 跳过空白字符，检查 [] 之间是否有内容
	const char *check = array_start + 1;
	while (check < array_end && (*check == ' ' || *check == '\t' || *check == '\n' || *check == '\r')) {
		check++;
	}
	if (check >= array_end) {
		// boxes 为空数组，无障碍物，valid 保持 0
		return;
	}

	// 检查 boxes 是否为 null
	if (strncmp(array_start + 1, "null", 4) == 0) {
		data->valid = 0;
		return;
	}

	// 遍历所有 box，找到距离最近的一个
	const char *p = array_start;
	int min_distance = -1;
	int best_cx = 0, best_cy = 0, best_cz = 0, best_width = 0;

	while ((p = strstr(p, "\"cx\"")) != NULL && p < array_end) {
		int cx, cy, cz, width;

		if (Parse_Single_Box(p, &cx, &cy, &cz, &width) == 0) {
			int distance = cx - width / 2;

			if (min_distance < 0 || distance < min_distance) {
				min_distance = distance;
				best_cx = cx;
				best_cy = cy;
				best_cz = cz;
				best_width = width;
			}
		}

		// 移动到下一个 box
		p = strstr(p, "}");
		if (!p) break;
		p++;
	}

	if (min_distance >= 0) {
		data->cx = Filter_Cx_Value(best_cx);
		data->cy = best_cy;
		data->cz = best_cz;
		data->width = Filter_Width_Value(best_width);
		data->min_distance = data->cx - data->width / 2;
		data->valid = 1;
	}
}

// ==================== UDP通信模块 ====================

/**
 * @brief 创建UDP socket并设置毫秒级超时
 * @param timeout_ms 接收超时毫秒数
 * @return socket fd, 失败返回 -1
 */
static int Create_Udp_Socket_Ms(int timeout_ms) {
	int sock_fd = socket(AF_INET, SOCK_DGRAM, 0);
	if (sock_fd < 0) {
		perror("[get_obstacle_dis] Failed to create UDP socket");
		return -1;
	}

	if (timeout_ms <= 0) {
		timeout_ms = 500;
	}

	struct timeval timeout;
	timeout.tv_sec = timeout_ms / 1000;
	timeout.tv_usec = (timeout_ms % 1000) * 1000;
	if (setsockopt(sock_fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) < 0) {
		perror("[get_obstacle_dis] Failed to set socket timeout");
		close(sock_fd);
		return -1;
	}

	return sock_fd;
}

/**
 * @brief 初始化UDP客户端套接字 (线程专用，长连接)
 */
static int Udp_Client_Init(void) {
	int sock_fd = Create_Udp_Socket_Ms(UDP_RECV_TIMEOUT_MS);
	if (sock_fd >= 0) {
		printf("[get_obstacle_dis] UDP client initialized\n");
	}
	return sock_fd;
}

/**
 * @brief 发送UDP请求并接收响应 (通用)
 * @param sock_fd   socket
 * @param port      目标端口
 * @param request   请求消息
 * @param response  响应缓冲区 (输出)
 * @param resp_size 响应缓冲区大小
 * @return 接收字节数, <0 表示失败
 */
static int Udp_Send_And_Recv(int sock_fd, int port, const char *request,
                              char *response, int resp_size) {
	struct sockaddr_in server_addr;
	socklen_t addr_len = sizeof(server_addr);

	memset(&server_addr, 0, sizeof(server_addr));
	server_addr.sin_family = AF_INET;
	server_addr.sin_port = htons(port);

	if (inet_pton(AF_INET, UDP_SERVER_IP, &server_addr.sin_addr) <= 0) {
		LOG_ERROR("[Invalid server IP address");
		return -1;
	}

	// 发送请求
	ssize_t send_len = sendto(sock_fd, request, strlen(request), 0,
	                          (struct sockaddr *)&server_addr, addr_len);
	if (send_len < 0) {
		LOG_ERROR("[Failed to send UDP request");
		return -1;
	}

	// 接收响应
	ssize_t recv_len = recvfrom(sock_fd, response, resp_size - 1, 0,
	                            (struct sockaddr *)&server_addr, &addr_len);
	if (recv_len < 0) {
		if (errno == EAGAIN || errno == EWOULDBLOCK) {
			LOG_ERROR("[UDP recv timeout (port=%d)\n", port);	
		} else {
			LOG_ERROR("[Failed to receive UDP response");
		}
		return -1;
	}

	response[recv_len] = '\0';
	return (int)recv_len;
}

/**
 * @brief 线程内请求 RESULT_UPDATE 并解析距离数据
 */
static int Udp_Request_And_Receive(int sock_fd, distance_data_t *data) {
	char buffer[BUFFER_SIZE] = {0};

	if (sock_fd < 0 || !data) {
		LOG_ERROR("[Invalid parameters");
		return -1;
	}

	// 1. 按当前行走方向路由到对应避障相机端口（当前测试车启用后向 14982 与右向 14984）
	int port;
	if (avoid_obstacle.dir == TF_front) {
		// 测试车无前避障相机，直接跳过（四相机环境恢复: port = UDP_PORT_FRONT;）
		return 0;
	} else if (avoid_obstacle.dir == TF_back) {
		if (FlashInfo.ZCollision_mode == 0) {
			return 0;
		}
		port = UDP_PORT_BACK;   // 14982 (ov_v_1)
	} else if (avoid_obstacle.dir == TF_left_F) {
		// 测试车无左避障相机，直接跳过（四相机环境恢复: port = UDP_PORT_LEFT;）
		return 0;
	} else if (avoid_obstacle.dir == TF_right_F) {
		if (FlashInfo.HCollision_mode == 0) {
			return 0;
		}
		port = UDP_PORT_RIGHT;  // 14984 (ov_v_3)
	} else {
		return 0;
	}

	// 2. 向对应相机的 ArmEntry 发送 RESULT_UPDATE 并等待 JSON 返回
	int ret = Udp_Send_And_Recv(sock_fd, port, REQUEST_MSG, buffer, BUFFER_SIZE);
	if (ret < 0) 
	{
		int vehicle_is_running;

		// 无有效响应时禁止解析buffer；仅车辆执行中上报雷达通信超时，对齐 shuttle-本地任务
		memset(data, 0, sizeof(*data));
		pthread_mutex_lock(&RamData_mutex);
		vehicle_is_running = (RamData.run_begin != order_stop);
		if (vehicle_is_running) {
			Err_radar_comm_timeout = 1;
			RamData.err_total = 1;
		}
		if (port == UDP_PORT_BACK) {
			RamData.back_camera_error = 1;
		} else if (port == UDP_PORT_RIGHT) {
			RamData.right_camera_error = 1;
		}
		// 四相机现场车故障位（后续恢复）：
		// 	if (port == UDP_PORT_FRONT) {
		// 		RamData.front_camera_error = 1;
		// 	} else if (port == UDP_PORT_LEFT) {
		// 		RamData.left_camera_error = 1;
		// 	}
		pthread_mutex_unlock(&RamData_mutex);
		if (port == UDP_PORT_BACK) {
			LOG_ERROR("后避障相机通信超时(port=%d)", port);
		} else if (port == UDP_PORT_RIGHT) {
			LOG_ERROR("右避障相机通信超时(port=%d)", port);
		}
		return -1;
	}

	// 3. 通信正常：清除该方向相机超时标志，并解析最近障碍物距离
	pthread_mutex_lock(&RamData_mutex);
	if (port == UDP_PORT_BACK) {
		RamData.back_camera_error = 0;
	} else if (port == UDP_PORT_RIGHT) {
		RamData.right_camera_error = 0;
	}
	pthread_mutex_unlock(&RamData_mutex);

	Parse_Json_Boxes(buffer, data);
	return 0;
}

// ==================== 线程控制模块 ====================

static pthread_t g_distance_thread_id = 0;
static volatile int g_distance_thread_running = 0;

/**
 * @brief 障碍物距离检测线程函数
 */
static void *Distance_Thread_Func(void *arg) {
	(void)arg;

	LOG_INFO("[Distance detection thread started");

	g_udp_socket_fd = Udp_Client_Init();
	if (g_udp_socket_fd < 0) {
		LOG_ERROR("[Failed to initialize UDP client");
		return NULL;
	}

	while (g_distance_thread_running) {
		// 切换避障检测区域（Zone 1/2）期间暂停轮询，避免与切区命令争用或误报超时
		if (g_udp_paused) {
			usleep(50000);
			continue;
		}

		distance_data_t temp_data = {0};
		int request_result = Udp_Request_And_Receive(g_udp_socket_fd, &temp_data);

		pthread_mutex_lock(&distance_mutex);
		if (request_result == 0) {
			g_data = temp_data;
		} else {
			// 通信失败后清除旧距离，避免继续使用上一次有效数据
			memset(&g_data, 0, sizeof(g_data));
		}
		pthread_mutex_unlock(&distance_mutex);

		usleep(UDP_REQUEST_INTERVAL_US);
	}

	LOG_INFO("[Distance detection thread stopped");
	return NULL;
}

static int Create_Distance_Thread(void) {
	if (g_distance_thread_running) {
		LOG_ERROR("[Thread already running");
		return -1;
	}

	g_distance_thread_running = 1;

	if (pthread_create(&g_distance_thread_id, NULL, Distance_Thread_Func, NULL) != 0) {
		LOG_ERROR("[Failed to create distance thread");
		g_distance_thread_running = 0;
		return -1;
	}

	LOG_INFO("[Distance thread created (id=%lu)\n", (unsigned long)g_distance_thread_id);
	return 0;
}

static int Stop_Distance_Thread(void) {
	if (!g_distance_thread_running) {
		LOG_ERROR("[Thread not running");
		return -1;
	}

	g_distance_thread_running = 0;

	if (pthread_join(g_distance_thread_id, NULL) != 0) {
		LOG_ERROR("[Failed to join distance thread");
		return -1;
	}

	g_distance_thread_id = 0;
	LOG_INFO("[Distance thread stopped");
	return 0;
}

// ==================== 索引切换/查询接口 ====================

/**
 * @brief 向指定端口发送命令并读取响应
 * @param port    目标端口
 * @param request 命令字符串
 * @param response 响应缓冲区
 * @param resp_size 缓冲区大小
 * @return 0-成功, -1-失败
 *
 * 每次调用创建独立的短连接 socket，不影响线程中的长连接
 */
static int Send_Command_To_Port(int port, const char *request,
                                 char *response, int resp_size) {
	int sock_fd = Create_Udp_Socket_Ms(UDP_CMD_TIMEOUT_MS);
	if (sock_fd < 0) {
		return -1;
	}

	int ret = Udp_Send_And_Recv(sock_fd, port, request, response, resp_size);
	close(sock_fd);

	if (ret < 0) {
		return -1;
	}
	return 0;
}

/**
 * @brief 切换区域索引
 * @param zone 索引值
 * @return 0-成功 (所有端口返回 SetZoneIndex SUCCESS), -1-失败
 */
static int Switch_Zone(int zone, int port) {
	char request[32];
	char response[BUFFER_SIZE];
	int ret2;
	if (port != UDP_PORT_FRONT && port != UDP_PORT_BACK &&
	    port != UDP_PORT_LEFT && port != UDP_PORT_RIGHT)
	{
		LOG_ERROR("[Invalid port (port=%d)\n", port);
		return -1;
	}

	snprintf(request, sizeof(request), REQUEST_SWITCH_ZONE_FMT, zone);
	LOG_INFO("[Switching to zone %d...\n", zone);

	// 向指定端口发送命令
	ret2 = Send_Command_To_Port(port, request, response, BUFFER_SIZE);
	if (ret2 == 0) {
		LOG_INFO("[port=%d response: %s\n", port, response);
		if (strstr(response, RESP_SWITCH_SUCCESS) == NULL) {
			ret2 = -1;
		}
	} else {
		LOG_ERROR("[Switch failed (no response): port=%d\n", port);
	}

	return (ret2 == 0) ? 0 : -1;
}

int Switch_To_Zone1(int port) {
	return Switch_Zone(1, port);
}

int Switch_To_Zone2(int port) {
	return Switch_Zone(2, port);
}

/**
 * @brief 获取当前区域索引
 * @param port 查询端口 (14981~14984)
 * @return 索引值, 失败返回 -1
 */
int Get_Zone_Index(int port) {
	char response[BUFFER_SIZE];

	if (Send_Command_To_Port(port, REQUEST_GET_ZONE, response, BUFFER_SIZE) != 0) {
		fprintf(stderr, "[get_obstacle_dis] Get zone index failed (port=%d)\n", port);
		return -1;
	}

	// LOG_INFO("[Get zone index (port=%d) response: %s\n", port, response);

	// 解析 CurrentZoneIndex:N
	const char *prefix = strstr(response, RESP_ZONE_PREFIX);
	if (!prefix) {
		fprintf(stderr, "[get_obstacle_dis] Unexpected response format\n");
		return -1;
	}

	int index;
	if (sscanf(prefix + strlen(RESP_ZONE_PREFIX), "%d", &index) == 1) {
		return index;
	}

	LOG_ERROR("[Failed to parse zone index\n");
	return -1;
}

// ==================== 对外接口函数 ====================

int Init_Udp_Socket(void) {
	printf("[get_obstacle_dis] ===== Initializing obstacle distance module =====\n");

	if (Create_Distance_Thread() != 0) {
		fprintf(stderr, "[get_obstacle_dis] Failed to create distance thread\n");
		return -1;
	}

	printf("[get_obstacle_dis] Obstacle distance module initialized successfully\n");
	return 0;
}

void Get_Distance_Data(distance_data_t *data) {
	pthread_mutex_lock(&distance_mutex);
	*data = g_data;

	// g_data.cx = 0;
	// g_data.cy = 0;
	// g_data.cz = 0;
	// g_data.width = 0;
	// g_data.min_distance = 0;
	pthread_mutex_unlock(&distance_mutex);
}

void Close_Udp_Socket(void) {
	printf("[get_obstacle_dis] ===== Deinitializing obstacle distance module =====\n");

	if (g_distance_thread_running) {
		Stop_Distance_Thread();
	}

	if (g_udp_socket_fd >= 0) {
		close(g_udp_socket_fd);
		g_udp_socket_fd = -1;
		printf("[get_obstacle_dis] UDP socket closed\n");
	}

	if (pthread_mutex_destroy(&distance_mutex) != 0) {
		fprintf(stderr, "[get_obstacle_dis] Failed to destroy mutex\n");
	} else {
		printf("[get_obstacle_dis] Mutex destroyed\n");
	}

	printf("[get_obstacle_dis] Obstacle distance module deinitialized\n");
}

void Pause_Udp_Request(void) {
	g_udp_paused = 1;
	printf("[get_obstacle_dis] UDP request paused\n");
}

void Resume_Udp_Request(void) {
	g_udp_paused = 0;
	printf("[get_obstacle_dis] UDP request resumed\n");
}

// ==================== 测试函数 ====================

int Main_Get_Distance(void) {
	printf("========================================\n");
	printf("UDP Distance Client Test\n");
	printf("========================================\n");
	printf("Server: %s\n", UDP_SERVER_IP);
	printf("Ports: ov_v=%d, ov_v_1=%d\n", UDP_PORT_RIGHT, UDP_PORT_BACK);
	printf("Request: %s\n", REQUEST_MSG);
	printf("========================================\n\n");

	if (Init_Udp_Socket() != 0) {
		return 1;
	}

	while (1) {
		distance_data_t data;
		Get_Distance_Data(&data);

		if (data.valid) {
			printf("\n[g_data] cx:%d cy:%d cz:%d width:%d min_distance:%d io_result:%d valid:%d\n\n",
			       data.cx, data.cy, data.cz, data.width,
			       data.min_distance, data.io_result, data.valid);
		}

		sleep(1);
	}

	Close_Udp_Socket();
	return 0;
}

int dis_main() {
	Main_Get_Distance();
	return 0;
}