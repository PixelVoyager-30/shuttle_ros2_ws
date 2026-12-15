/**
 * @file camera_udp.c
 * @brief 避障索引模块 - 通过UDP与距离传感器通信，获取前/后避障索引
 */

#include "camera_udp.h"
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <string.h>
#include <unistd.h>
#include <stdio.h>
#include <time.h>
#include <pthread.h>
#include <errno.h>
#include <fcntl.h>
#include <sys/time.h>

/* ==================== 配置宏定义 ==================== */

#define FOUR_CAMERA     0   //样车只有2个相机，四个都装后开启

#define CAMERA_UDP_IP_FRONT  "192.168.2.83"
#define CAMERA_UDP_IP_BACK   "192.168.2.84"
#define CAMERA_UDP_IP_LEFT   "192.168.2.85"
#define CAMERA_UDP_IP_RIGHT  "192.168.2.86"
#define CAMERA_UDP_PORT      6688
#define LOCAL_IP                "192.168.2.2"   // 指定本机出口网卡IP（留空则系统自动选择）

#define BUFFER_SIZE            24
#define FRAME_HEAD_0           0xAC
#define FRAME_HEAD_1           0xED
#define FRAME_CMD_0            0x04
#define FRAME_CMD_1            0x10

// 超时配置
#define UDP_RECV_TIMEOUT_SEC   2   // UDP 接收超时（秒）
#define HEARTBEAT_TIMEOUT_SEC   10  // 通信心跳超时，超过此时间无数据认为通信异常


/**
 * @brief 避障索引数据结构体
 */
typedef struct {
    int front_index;      // 前避障索引，-1表示未收到
    int back_index;       // 后避障索引，-1表示未收到
    int front_recv_valid; // 前避障数据有效标志
    int back_recv_valid;  // 后避障数据有效标志
} avoidance_index_t;


static int g_front_udp_sockfd = -1;
static int g_back_udp_sockfd = -1;

// 远程设备目标地址
static struct sockaddr_in g_front_dest_addr;
static struct sockaddr_in g_back_dest_addr;

// 线程安全数据
static avoidance_index_t g_avoidance_data = {-1, -1, 0, 0};
static pthread_mutex_t g_avoidance_mutex = PTHREAD_MUTEX_INITIALIZER;

// 线程句柄和运行标志
static pthread_t g_camera_udp_thread_id = 0;
static volatile int g_camera_udp_running = 0;

// 接收时间戳（用于心跳检测）
static time_t g_front_recv_timestamp = 0;
static time_t g_back_recv_timestamp  = 0;

/**
 * @brief 记录当前时间戳
 */
static time_t get_current_time(void)
{
    return time(NULL);
}

/**
 * @brief 检查数据帧头是否合法
 * @param data 数据缓冲区
 * @param len 数据长度
 * @return 0-合法, -1-非法
 */
static int check_frame_header(const unsigned char *data, int len)
{
    if (data == NULL || len < 5) {
        return -1;
    }
    if (data[0] != FRAME_HEAD_0 || data[1] != FRAME_HEAD_1) {
        return -1;
    }
    if (data[2] != FRAME_CMD_0 || data[3] != FRAME_CMD_1) {
        return -1;
    }
    return 0;
}

/**
 * @brief 打印调试数据帧
 * @param tag 标签（"front" / "back"）
 * @param data 数据缓冲区
 * @param len 数据长度
 */
static void dump_frame( const unsigned char *data, int len)
{
    for (int i = 0; i < len && i < 8; i++) {
        printf("%02X ", data[i]);
    }
    printf("\n");
}

/* ==================== UDP 底层通信 ==================== */

/**
 * @brief 初始化 UDP socket
 * @param local_ip 本机出口网卡IP（NULL或空字符串表示系统自动选择）
 * @param remote_ip 远程目标IP
 * @param remote_port 远程目标端口
 * @param dest_addr 输出：远程目标地址
 * @return 成功返回 socket fd，失败返回 -1
 *
 * 流程: socket() -> bind(本机IP, 端口0) -> connect(远程IP)
 */
static int udp_socket_init(const char *local_ip, const char *remote_ip,int remote_port)
{
    int sockfd;
    struct sockaddr_in localaddr;
    struct sockaddr_in remoteaddr;

    sockfd = socket(AF_INET, SOCK_DGRAM, 0);
    if (sockfd < 0) {
        perror("[camera_udp] socket() failed");
        return -1;
    }

    // 设置接收超时，避免 recv() 永久阻塞
    struct timeval timeout;
    timeout.tv_sec = UDP_RECV_TIMEOUT_SEC;
    timeout.tv_usec = 0;
    if (setsockopt(sockfd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) < 0) {
        perror("[camera_udp] setsockopt(SO_RCVTIMEO) failed");
        close(sockfd);
        return -1;
    }

    // 绑定本机出口网卡（端口0由系统自动分配）
    memset(&localaddr, 0, sizeof(localaddr));
    localaddr.sin_family = AF_INET;
    if (local_ip != NULL && strlen(local_ip) > 0) {
        if (inet_pton(AF_INET, local_ip, &localaddr.sin_addr) <= 0) {
            fprintf(stderr, "[camera_udp] Invalid local IP: %s\n", local_ip);
            close(sockfd);
            return -1;
        }
    } else {
        localaddr.sin_addr.s_addr = htonl(INADDR_ANY);
    }
    localaddr.sin_port = htons(0);

    if (bind(sockfd, (struct sockaddr *)&localaddr, sizeof(localaddr)) < 0) {
        perror("[camera_udp] bind() failed");
        close(sockfd);
        return -1;
    }

    // connect 绑定远程目标，send/recv 无需再指定地址
    memset(&remoteaddr, 0, sizeof(remoteaddr));
    remoteaddr.sin_family = AF_INET;
    if (inet_pton(AF_INET, remote_ip, &remoteaddr.sin_addr) <= 0) {
        fprintf(stderr, "[camera_udp] Invalid remote IP: %s\n", remote_ip);
        close(sockfd);
        return -1;
    }
    remoteaddr.sin_port = htons(remote_port);

    if (connect(sockfd, (struct sockaddr *)&remoteaddr, sizeof(remoteaddr)) < 0) {
        perror("[camera_udp] connect() failed");
        close(sockfd);
        return -1;
    }

    return sockfd;
}

/**
 * @brief 发送 UDP 数据
 */
static int udp_send_data(int sockfd, unsigned char *data, int len)
{
    if (sockfd < 0 || data == NULL || len <= 0) {
        return -1;
    }
    return send(sockfd, data, len, 0);
}

/**
 * @brief 接收并解析 UDP 数据帧
 * @param sockfd socket 描述符
 * @param data 输出数据缓冲区
 * @param len 缓冲区最大长度
 * @return >=0 收到的字节数, -1 失败/无效帧
 */
static int udp_recv_and_parse(int sockfd, unsigned char *data, int len)
{
    if (sockfd < 0) {
        return -1;
    }

    int recv_len = recv(sockfd, data, len, 0);
    if (recv_len < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
            // 超时，不算错误（设备可能暂时未发数据）
            return -1;
        }
        perror("[camera_udp] recv() failed");
        return -1;
    }
    if (recv_len == 0) {
        return -1;
    }

    // dump_frame(data, recv_len);

    // 解析数据 AC ED 04 10 01 00 00 00   //01表示避障索引为1
    if (recv_len < 8) {
        fprintf(stderr, "[camera_udp] recv_len too short: %d\n", recv_len);
        return -1;
    }
    if (check_frame_header(data, recv_len) < 0) {
        fprintf(stderr, "[camera_udp] invalid frame header\n");
        return -1;
    }

    // 第5字节为避障索引值
    unsigned char avoidance_index = data[4];

    pthread_mutex_lock(&g_avoidance_mutex);
    if (sockfd == g_front_udp_sockfd) {
        g_avoidance_data.front_index = avoidance_index;
        g_avoidance_data.front_recv_valid = 1;
        g_front_recv_timestamp = get_current_time();
    } else if (sockfd == g_back_udp_sockfd) {
        g_avoidance_data.back_index = avoidance_index;
        g_avoidance_data.back_recv_valid = 1;
        g_back_recv_timestamp = get_current_time();
    }
    pthread_mutex_unlock(&g_avoidance_mutex);

    return recv_len;
}

/* ==================== 线程控制模块 ==================== */

/**
 * @brief 发送建立连接命令 AC ED 04 00 00 00 00 00
 */
static int camera_udp_connect(int sockfd)
{
    if (sockfd < 0) {
        return -1;
    }
    unsigned char connect_data[8] = {0xAC, 0xED, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00};
    return udp_send_data(sockfd, connect_data, 8);
}

/**
 * @brief 发送切换避障索引命令
 * @param sockfd socket 描述符
 * @param indexNum 目标索引（1 或 2）
 * @return 0-成功, -1-失败
 */
static int camera_udp_switch_index(int sockfd, int index_num)
{
    if (sockfd < 0) {
        return -1;
    }
    unsigned char data[8] = {
        0xAC, 0xED, 0x04, 0x1A,
        0x00, 0x00, 0x00,
        (unsigned char)index_num
    };
    return udp_send_data(sockfd, data, 8); 
}

/**
 * @brief 避障索引检测线程函数
 */
static void *camera_udp_thread(void *arg)
{
    (void)arg;

    printf("[camera_udp] Thread started\n");

    // ---------- 初始化前后两个 UDP 连接 ----------
    g_front_udp_sockfd = udp_socket_init(LOCAL_IP, CAMERA_UDP_IP_FRONT,
                                          CAMERA_UDP_PORT);
    if (g_front_udp_sockfd < 0) {
        fprintf(stderr, "[camera_udp] Front UDP init failed\n");
        return NULL;
    }
    g_back_udp_sockfd = udp_socket_init(LOCAL_IP, CAMERA_UDP_IP_BACK,
                                          CAMERA_UDP_PORT);
    if (g_back_udp_sockfd < 0) {
        fprintf(stderr, "[camera_udp] Back UDP init failed\n");
        return NULL;
    }

    #if FOUR_CAMERA
    //左右两个udp连接都初始化
    g_left_udp_sockfd = udp_socket_init(LOCAL_IP, CAMERA_UDP_IP_LEFT,
                                          CAMERA_UDP_PORT);
    if (g_left_udp_sockfd < 0) {
        fprintf(stderr, "[camera_udp] Left UDP init failed\n");
        return NULL;
    }
    g_right_udp_sockfd = udp_socket_init(LOCAL_IP, CAMERA_UDP_IP_RIGHT,
                                          CAMERA_UDP_PORT);
    if (g_right_udp_sockfd < 0) {
        fprintf(stderr, "[camera_udp] Right UDP init failed\n");
        return NULL;
    }
    #endif // FOUR_CAMERA


    // ---------- 发送建连命令 ----------
    camera_udp_connect(g_front_udp_sockfd);
    #if FOUR_CAMERA
    camera_udp_connect(g_back_udp_sockfd);
    #endif // FOUR_CAMERA
    usleep(100000);  // 等待 100ms 让设备准备好

    unsigned char front_recv_buf[BUFFER_SIZE];
    unsigned char back_recv_buf[BUFFER_SIZE];

    int front_switch_index = 1;
    time_t last_switch_time = get_current_time();

    // ---------- 主循环 ----------
    while (g_camera_udp_running) 
    {
        time_t now = get_current_time();

        // 接收前避障数据
        udp_recv_and_parse(g_front_udp_sockfd, front_recv_buf,
                            sizeof(front_recv_buf));
        //接收后避障数据                    
        #if FOUR_CAMERA
        udp_recv_and_parse(g_back_udp_sockfd, back_recv_buf,
                            sizeof(back_recv_buf));
        #endif

        // 心跳超时检测
        if (g_front_recv_timestamp > 0 &&
            (now - g_front_recv_timestamp) >= HEARTBEAT_TIMEOUT_SEC) {
            fprintf(stderr, "[camera_udp] Front heartbeat timeout (>%ds), no data received\n",
                    HEARTBEAT_TIMEOUT_SEC);
        }

        usleep(10000);  // 10ms 周期
    }

    // ---------- 清理 ----------
    if (g_front_udp_sockfd >= 0) {
        close(g_front_udp_sockfd);
        g_front_udp_sockfd = -1;
    }
    if (g_back_udp_sockfd >= 0) {
        close(g_back_udp_sockfd);
        g_back_udp_sockfd = -1;
    }

    printf("[camera_udp] Thread stopped\n");
    return NULL;
}

/**
 * @brief 创建避障索引检测线程
 */
static int create_camera_udp_thread(void)
{
    if (g_camera_udp_running) {
        fprintf(stderr, "[camera_udp] Thread already running\n");
        return -1;
    }

    g_camera_udp_running = 1;
    if (pthread_create(&g_camera_udp_thread_id, NULL,
                       camera_udp_thread, NULL) != 0) {
        perror("[camera_udp] pthread_create() failed");
        g_camera_udp_running = 0;
        return -1;
    }

    printf("[camera_udp] Thread created (id=%lu)\n",
           (unsigned long)g_camera_udp_thread_id);
    return 0;
}

/**
 * @brief 停止避障索引检测线程
 */
static int stop_camera_udp_thread(void)
{
    if (!g_camera_udp_running) {
        return 0;
    }

    g_camera_udp_running = 0;

    if (pthread_join(g_camera_udp_thread_id, NULL) != 0) {
        perror("[camera_udp] pthread_join() failed");
        return -1;
    }

    g_camera_udp_thread_id = 0;
    printf("[camera_udp] Thread exited\n");
    return 0;
}

/* ==================== 对外接口函数 ==================== */

/**
 * @brief 初始化避障索引UDP模块
 * @return 0-成功, -1-失败
 */
int camera_udp_init(void)
{
    printf("[camera_udp] ===== Initializing camera UDP module =====\n");

    if (create_camera_udp_thread() != 0) {
        fprintf(stderr, "[camera_udp] Failed to create thread\n");
        return -1;
    }

    printf("[camera_udp] Module initialized successfully\n");
    return 0;
}

/**
 * @brief 关闭避障索引UDP模块，释放资源
 */
void camera_udp_close(void)
{
    printf("[camera_udp] ===== Closing camera UDP module =====\n");

    if (g_camera_udp_running) {
        stop_camera_udp_thread();
    }

    if (pthread_mutex_destroy(&g_avoidance_mutex) != 0) {
        fprintf(stderr, "[camera_udp] Failed to destroy mutex\n");
    } else {
        printf("[camera_udp] Mutex destroyed\n");
    }

    printf("[camera_udp] Module closed\n");
}

/**
 * @brief 获取前避障索引（线程安全）
 * @return 前避障索引值，-1表示未收到有效数据
 */
int camera_get_front_index(void)
{
    int index = -1;
    pthread_mutex_lock(&g_avoidance_mutex);
//    if(g_avoidance_data.front_recv_valid)
    {
        index = g_avoidance_data.front_index;
        g_avoidance_data.front_recv_valid = 0;
    }    
    pthread_mutex_unlock(&g_avoidance_mutex);
    return index;
}

/**
 * @brief 获取后避障索引（线程安全）
 * @return 后避障索引值，-1表示未收到有效数据
 */
int camera_get_back_index(void)
{
    int index = -1;
    pthread_mutex_lock(&g_avoidance_mutex);
//    if(g_avoidance_data.back_recv_valid)
    {
        index = g_avoidance_data.back_index;
        g_avoidance_data.back_recv_valid = 0;
    }    
    pthread_mutex_unlock(&g_avoidance_mutex);
    return index;
}

/**
 * @brief 切换前避障索引
 * @param indexNum 目标索引（1 或 2）
 */
void camera_change_front_index(int index_num)
{
    if (index_num != 1 && index_num != 2) {
        fprintf(stderr, "[camera_udp] Invalid index: %d (expected 1 or 2)\n", index_num);
        return;
    }
    if (g_front_udp_sockfd >= 0) {
        camera_udp_switch_index(g_front_udp_sockfd, index_num);
        printf("[camera_udp] Change front index -> %d\n", index_num);
    }
}

/**
 * @brief 切换后避障索引（线程安全）
 * @param indexNum 目标索引（1 或 2）
 */
void camera_change_back_index(int index_num)
{
    if (index_num != 1 && index_num != 2) {
        fprintf(stderr, "[camera_udp] Invalid index: %d (expected 1 or 2)\n", index_num);
        return;
    }
    if (g_back_udp_sockfd >= 0) {
        camera_udp_switch_index(g_back_udp_sockfd, index_num);
        printf("[camera_udp] Change back index -> %d\n", index_num);
    }
}

/* ==================== 测试入口 ==================== */

/**
 * @brief 避障索引模块测试入口
 * @return 0-成功
 *
 * 初始化模块并每秒打印前后避障索引
 */
int camera_main_test(void)
{

    if (camera_udp_init() != 0) {
        return -1;
    }

    while (1) {
        sleep(1);
        printf("[camera_udp] front_index=%d, back_index=%d\n",
               camera_get_front_index(),
               camera_get_back_index());
    }

    camera_udp_close();
    return 0;
}