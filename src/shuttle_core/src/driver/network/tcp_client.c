#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <errno.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <sys/time.h>
#include <pthread.h>

//#include "../middle/WCS.h"
#include "../../app/rcs.h"
#include "../../common/typestr.h"
#include "tcp_client.h"
#include "../../app/distance_calculator.h"
#include "../../app/rssi_collector.h"
#include "../../common/fleet_state_reporter.h"

// 配置
//#define SERVER_IP "127.0.0.1"
//#define SERVER_PORT 8080
#define SERVER_IP    "10.10.102.34"
#define SERVER_PORT 20000

#define BUFFER_SIZE 512
#define REPORT_INTERVAL_MS 500

// 超时检测配置
#define TIMEOUT_CHECK_INTERVAL_MS 500   // 每500ms检测一次
#define MAX_SEND_WITHOUT_RECV 60        // 最大发送未接收次数
#define TIMEOUT_TIME_MS 30000           // 超时时间30秒

// TCP客户端线程ID
static pthread_t g_tcp_client_thread = 0;
static int g_tcp_client_initialized = 0;

// 客户端状态
typedef struct {
    int connected;
    int socket_fd;
    unsigned char recv_buffer[BUFFER_SIZE];
    int recv_len;
    // unsigned char send_buffer[BUFFER_SIZE];
    // int send_len;
    long long last_recv_time;      // 最后接收时间
    long long last_send_time;       // 最后发送时间
    int send_count_without_recv;    // 发送未接收计数
} TCPClient;

// 全局客户端实例
static TCPClient g_tcp_client = {0, -1, {0}, 0, 0, 0, 0};
my_lwip_send_struct_t lwip_send_struct;


// 获取当前时间（毫秒）
static long long get_current_time_ms(void) {
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return (long long)tv.tv_sec * 1000 + tv.tv_usec / 1000;
}

// 初始化客户端连接
int tcp_client_connect(const char *server_ip, int port) {
    int sock_fd = socket(AF_INET, SOCK_STREAM, 0);
    if (sock_fd < 0) {
        perror("Failed to create socket");
        return -1;
    }

    // 设置超时
    struct timeval timeout;
    timeout.tv_sec = 5;
    timeout.tv_usec = 0;
    setsockopt(sock_fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
    setsockopt(sock_fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));

    struct sockaddr_in server_addr;
    memset(&server_addr, 0, sizeof(server_addr));
    server_addr.sin_family = AF_INET;
    server_addr.sin_port = htons(port);
    inet_pton(AF_INET, server_ip, &server_addr.sin_addr);

    if (connect(sock_fd, (struct sockaddr *)&server_addr, sizeof(server_addr)) < 0) {
        perror("Failed to connect to server");
        close(sock_fd);
        return -1;
    }

    printf("[tcp_client] Connected to %s:%d\n", server_ip, port);

    g_tcp_client.socket_fd = sock_fd;
    g_tcp_client.connected = 1;

    return sock_fd;
}

// 断开连接
void tcp_client_disconnect(void) {
    if (g_tcp_client.socket_fd >= 0) {
        close(g_tcp_client.socket_fd);
        g_tcp_client.socket_fd = -1;
        g_tcp_client.connected = 0;
        g_tcp_client.last_recv_time = 0;
        g_tcp_client.send_count_without_recv = 0;
        printf("[tcp_client] Disconnected\n");
    }
}

// 重置超时检测计数器
void tcp_client_reset_timeout(void) {
    g_tcp_client.last_recv_time = get_current_time_ms();
    g_tcp_client.send_count_without_recv = 0;
}

// 发送数据
int tcp_client_send(const void *data, int len) {
    if (!g_tcp_client.connected || g_tcp_client.socket_fd < 0) {
        fprintf(stderr, "[tcp_client] Not connected\n");
        return -1;
    }

    int sent = send(g_tcp_client.socket_fd, data, len, 0);
    if (sent < 0) {
        perror("[tcp_client] Send failed");
        tcp_client_disconnect();
        return -1;
    }

    // 更新发送时间和计数
    g_tcp_client.last_send_time = get_current_time_ms();
    g_tcp_client.send_count_without_recv++;

    return sent;
}


// TCP客户端线程
void *rcs_tcp_client_thread(void *arg) {
    int recv_len;
    long long last_report_time = 0;
    long long last_timeout_check_time = 0;
    long long current_time;
    fd_set read_fds;
    struct timeval timeout;
    int ret;
    int reconnect_count = 0;

    printf("[tcp_client] Starting client thread...\n");

    // 主循环：连接→处理→断开→重连
    while (1) {
        // 尝试连接服务器
        char my_server_ip[16] = {0};
        int my_server_port = FlashInfo.udp_demo_port;
        printf("client 连接的服务器端口号：%d\n",my_server_port);
        snprintf(my_server_ip, sizeof(my_server_ip), "%d.%d.%d.%d", FlashInfo.remoteip[0], FlashInfo.remoteip[1], FlashInfo.remoteip[2], FlashInfo.remoteip[3]);
        if (tcp_client_connect(my_server_ip, my_server_port) < 0) {        
        //if (tcp_client_connect(SERVER_IP, SERVER_PORT) < 0) {
            fprintf(stderr, "[tcp_client] Connection failed, retry in 3 seconds...\n");
            sleep(3);
            continue;
        }

        printf("[tcp_client] Connected successfully (attempt %d)\n", reconnect_count + 1);

        // 初始化超时检测
        tcp_client_reset_timeout();
        last_report_time = 0;
        last_timeout_check_time = 0;

        // 连接处理循环
        while (1) {
            FD_ZERO(&read_fds);
            FD_SET(g_tcp_client.socket_fd, &read_fds);
            timeout.tv_sec = 0;
            timeout.tv_usec = 50000;  // 50ms

            ret = select(g_tcp_client.socket_fd + 1, &read_fds, NULL, NULL, &timeout);

            if (ret < 0) {
                perror("[tcp_client] Select failed");
                break;  // 跳出内层循环，触发重连
            }

            // 接收数据
            if (FD_ISSET(g_tcp_client.socket_fd, &read_fds)) {
                memset(g_tcp_client.recv_buffer, 0, LWIP_RX_BUFSIZE);
                recv_len = recv(g_tcp_client.socket_fd, g_tcp_client.recv_buffer, LWIP_RX_BUFSIZE, 0);

                if (recv_len <= 0) {
                    printf("[tcp_client] Server disconnected\n");
                    break;  // 跳出内层循环，触发重连
                }
                //解析数据（上位机 PES 下发）
                Rcs_shuttle_with_source(g_tcp_client.recv_buffer, recv_len, SHUTTLE_TASK_SOURCE_PES);

                // 接收到数据，重置超时计数器
                tcp_client_reset_timeout();
            }

            // 超时检测：每500ms检测一次
            current_time = get_current_time_ms();
            if (current_time - last_timeout_check_time >= TIMEOUT_CHECK_INTERVAL_MS) {
                last_timeout_check_time = current_time;

                // 检测是否超过最大发送未接收次数（60次，约30秒）
                if (g_tcp_client.send_count_without_recv >= MAX_SEND_WITHOUT_RECV) {
                    fprintf(stderr, "[tcp_client] Timeout: Sent %d times without receiving response\n",
                            g_tcp_client.send_count_without_recv);
                    break;  // 跳出内层循环，触发重连
                }

                // 检测是否超过超时时间（30秒）
                if (g_tcp_client.last_recv_time > 0 &&
                    (current_time - g_tcp_client.last_recv_time) > TIMEOUT_TIME_MS) {
                    fprintf(stderr, "[tcp_client] Timeout: No response received for %lld ms\n", TIMEOUT_TIME_MS);
                    break;  // 跳出内层循环，触发重连
                }
            }

            // 每500ms主动上报数据
            if (current_time - last_report_time >= REPORT_INTERVAL_MS) {
                last_report_time = current_time;
                RCS_huade_ack();
            }
            // 发送应答数据
            if (lwip_send_struct.send_len > 0) {
                tcp_client_send(lwip_send_struct.send_buf, lwip_send_struct.send_len);
                //printf("[tcp_client] Sent ack, length: %d\n", WcsTrx.ackLen);
                //WcsTrx.ackLen = 0;
                lwip_send_struct.send_len = 0;
            }

            usleep(10000);  // 10ms
        }

        // 内层循环退出，断开连接
        tcp_client_disconnect();
        reconnect_count++;

        // 等待后重连
        printf("[tcp_client] Connection lost, retry in 3 seconds... (total reconnects: %d)\n", reconnect_count);
        sleep(3);
    }

    // 这个return实际上不会执行到，因为外层是while(1)
    printf("[tcp_client] Thread exiting...\n");
    return NULL;
}


// 初始化TCP客户端
int Tcp_Client_Init(void) {
    if (g_tcp_client_initialized) {
        printf("[tcp_client] Already initialized\n");
        return 0;
    }

    printf("[tcp_client] Initializing...\n");

    // 创建TCP客户端线程
    if (pthread_create(&g_tcp_client_thread, NULL, rcs_tcp_client_thread, NULL) != 0) {
        perror("[tcp_client] Failed to create client thread");
        return -1;
    }
    sleep(1);

    g_tcp_client_initialized = 1;
    printf("[tcp_client] Initialized successfully\n");
    return 0;
}

// 销毁TCP客户端
void Tcp_Client_Close(void) {
    if (!g_tcp_client_initialized) {
        return;
    }

    printf("[tcp_client] Destroying...\n");

    // 断开连接
    tcp_client_disconnect();

    // 取消并等待线程结束
    if (g_tcp_client_thread != 0) {
        pthread_cancel(g_tcp_client_thread);
        pthread_join(g_tcp_client_thread, NULL);
        g_tcp_client_thread = 0;
    }
    DistanceClose();

    g_tcp_client_initialized = 0;
    printf("[tcp_client] Destroyed\n");
}






int tcp_main_test(int argc, char *argv[]) {
    // 支持命令行参数
    const char *server_ip = SERVER_IP;
    int port = SERVER_PORT;

    if (argc >= 2) {
        server_ip = argv[1];
    }
    if (argc >= 3) {
        port = atoi(argv[2]);
    }

    // 打印启动信息
    printf("========================================\n");
    printf("TCP Client\n");
    printf("========================================\n");
    printf("Server: %s:%d\n", server_ip, port);
    printf("Timeout: %d ms (max %d sends without recv)\n", TIMEOUT_TIME_MS, MAX_SEND_WITHOUT_RECV);
    printf("Report interval: %d ms\n", REPORT_INTERVAL_MS);
    printf("========================================\n\n");

    // 创建客户端线程
    pthread_t tid;
    if (pthread_create(&tid, NULL, rcs_tcp_client_thread, NULL) != 0) {
        perror("Failed to create client thread");
        return 1;
    }

    // 等待线程结束（实际上不会结束）
    pthread_join(tid, NULL);

    return 0;
}