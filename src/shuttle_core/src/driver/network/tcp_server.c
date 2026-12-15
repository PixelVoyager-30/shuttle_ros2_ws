#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <time.h>

#include "../../common/typestr.h"
#include "../../common/log.h"
#include "../../app/wcs.h"
#include "../can/can_drive.h"
#include "../../middleware/motor.h"

#include <sys/types.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <pthread.h>
#include <sys/time.h>

#define TCP_PORT	4002
#define TCP_SERVER_IP	"0.0.0.0"
#define MAX_CONNECTIONS	5
#define BUFFER_SIZE	512
#define REPORT_INTERVAL_MS	500
#define ACCEPT_TIMEOUT_MS	200
#define CLIENT_STOP_TIMEOUT_S	3

typedef struct {
    int client_fd;
    struct sockaddr_in client_addr;
} tcp_thread_param_t;

static int tcp_server_fd = -1;
static pthread_t tcp_server_tid = 0;
static volatile sig_atomic_t tcp_server_running = 0;
static volatile unsigned int tcp_server_generation = 0;

/* 同一时间只允许一个 WCS 客户端连接 */
static int tcp_client_fd = -1;
static int tcp_client_active = 0;
static pthread_mutex_t tcp_state_mutex = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t tcp_client_exit_cond = PTHREAD_COND_INITIALIZER;

extern unsigned int err_total;

long long Get_Current_Time_Ms(void)
{
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return (long long)tv.tv_sec * 1000 + tv.tv_usec / 1000;
}

/* 发送完整缓冲区，避免短写；MSG_NOSIGNAL 防止客户端断开时触发 SIGPIPE */
static int tcp_send_all(int fd, const unsigned char *buf, int len)
{
    int sent = 0;

    while (sent < len) {
        ssize_t n = send(fd, buf + sent, len - sent, MSG_NOSIGNAL);
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            return -1;
        }
        if (n == 0) {
            return -1;
        }
        sent += (int)n;
    }
    return 0;
}

void *Wcs_Tcp_Client_Thread(void *arg)
{
    tcp_thread_param_t *param = (tcp_thread_param_t *)arg;
    int client_fd = param->client_fd;
    char client_ip[INET_ADDRSTRLEN];
    unsigned char buffer[BUFFER_SIZE];
    int recv_len;
    long long last_report_time = 0;
    long long current_time;
    fd_set read_fds;
    struct timeval timeout;
    int ret;
    unsigned int my_generation;

    inet_ntop(AF_INET, &(param->client_addr.sin_addr), client_ip, INET_ADDRSTRLEN);
    printf("TCP客户端连接: %s:%d\n", client_ip, ntohs(param->client_addr.sin_port));

    free(param);

    pthread_mutex_lock(&tcp_state_mutex);
    my_generation = tcp_server_generation;
    pthread_mutex_unlock(&tcp_state_mutex);

    while (tcp_server_running && my_generation == tcp_server_generation)
    {
        FD_ZERO(&read_fds);
        FD_SET(client_fd, &read_fds);
        timeout.tv_sec = 0;
        timeout.tv_usec = 50000;

        ret = select(client_fd + 1, &read_fds, NULL, NULL, &timeout);

        if (!tcp_server_running) {
            break;
        }

        if (ret < 0)
        {
            if (errno == EINTR) {
                continue;
            }
            perror("TCP select失败");
            break;
        }

        if (ret > 0 && FD_ISSET(client_fd, &read_fds))
        {
            memset(buffer, 0, BUFFER_SIZE);
            recv_len = recv(client_fd, buffer, BUFFER_SIZE, 0);

            if (recv_len < 0 && errno == EINTR) {
                continue;
            }

            if (recv_len <= 0) {
                printf("TCP客户端断开: %s\n", client_ip);
                break;
            }

            if (!tcp_server_running) {
                break;
            }

            if (recv_len <= (int)sizeof(WcsTrx.RxBuf)) {
                memcpy(WcsTrx.RxBuf, buffer, recv_len);
                WcsTrx.RxCnt = recv_len;
                WcsTrx.RxOk = 1;

                WCS_TCP();
            }
        }

        current_time = Get_Current_Time_Ms();
        if (tcp_server_running && current_time - last_report_time >= REPORT_INTERVAL_MS)
        {
            int stopped;
            unsigned int current_err;

            last_report_time = current_time;

            /* 先取出状态再解锁，避免重复解锁和锁外读取共享数据 */
            pthread_mutex_lock(&RamData_mutex);
            stopped = (RamData.run_begin == order_stop);
            current_err = RamData.err_total;
            pthread_mutex_unlock(&RamData_mutex);

            if (stopped) {
                WCS_Ack(current_err ? 1 : 0);
            } else {
                WCS_Ack(2);
            }
        }

        if (tcp_server_running && WcsTrx.ackLen > 0)
        {
            if (tcp_send_all(client_fd, WcsTrx.ackbuf, WcsTrx.ackLen) < 0) {
                printf("TCP客户端发送失败: %s\n", client_ip);
                WcsTrx.ackLen = 0;
                break;
            }
            // printf("TCP主动上报信息，长度: %d\n", WcsTrx.ackLen);
            WcsTrx.ackLen = 0;
        }
        usleep(10000);
    }

    /* 清理连接，并通知 Tcp_Server_Stop() 客户端线程已退出 */
    pthread_mutex_lock(&tcp_state_mutex);
    if (tcp_client_fd == client_fd)
    {
        tcp_client_fd = -1;
        tcp_client_active = 0;
    }
    shutdown(client_fd, SHUT_RDWR);
    close(client_fd);
    pthread_cond_signal(&tcp_client_exit_cond);
    pthread_mutex_unlock(&tcp_state_mutex);

    printf("TCP客户端线程退出: %s\n", client_ip);
    return NULL;
}

int Tcp_Server_Start(void)
{
    int ret;
    struct sockaddr_in server_addr;
    int opt = 1;
    int flags;

    if (tcp_server_fd >= 0) {
        tcp_server_running = 1;
        LOG_WARN("TCP服务端已在运行，忽略重复启动");
        return 0;
    }

    tcp_server_fd = socket(AF_INET, SOCK_STREAM, 0);
    if (tcp_server_fd < 0) {
        LOG_ERROR("TCP服务端套接字创建失败");
        return -1;
    }

    ret = setsockopt(tcp_server_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
    if (ret < 0) {
        LOG_ERROR("TCP服务端套接字选项设置失败");
        close(tcp_server_fd);
        tcp_server_fd = -1;
        return -1;
    }

    memset(&server_addr, 0, sizeof(server_addr));
    server_addr.sin_family = AF_INET;
    server_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    server_addr.sin_port = htons(TCP_PORT);

    ret = bind(tcp_server_fd, (struct sockaddr *)&server_addr, sizeof(server_addr));
    if (ret < 0) {
        LOG_ERROR("TCP服务端绑定失败");
        close(tcp_server_fd);
        tcp_server_fd = -1;
        return -1;
    }

    ret = listen(tcp_server_fd, MAX_CONNECTIONS);
    if (ret < 0) {
        LOG_ERROR("TCP服务端监听失败");
        close(tcp_server_fd);
        tcp_server_fd = -1;
        return -1;
    }

    /* accept 使用非阻塞 + select，停止时不会被 accept 卡住 */
    flags = fcntl(tcp_server_fd, F_GETFL, 0);
    if (flags >= 0) {
        fcntl(tcp_server_fd, F_SETFL, flags | O_NONBLOCK);
    }

    tcp_server_running = 1;

    LOG_INFO("TCP服务端启动成功，监听端口: %d\n", TCP_PORT);

    return 0;
}

void Tcp_Server_Loop(void)
{
    int client_fd;
    struct sockaddr_in client_addr;
    socklen_t client_len;
    pthread_t tid;
    tcp_thread_param_t *param;
    fd_set read_fds;
    struct timeval timeout;
    int ret;
    int listen_fd = tcp_server_fd;

    LOG_INFO("TCP服务端等待客户端连接...\n");

    while (tcp_server_running) {
        if (listen_fd < 0) {
            break;
        }

        FD_ZERO(&read_fds);
        FD_SET(listen_fd, &read_fds);
        timeout.tv_sec = 0;
        timeout.tv_usec = ACCEPT_TIMEOUT_MS * 1000;

        ret = select(listen_fd + 1, &read_fds, NULL, NULL, &timeout);

        if (!tcp_server_running) {
            break;
        }

        if (ret < 0) {
            if (errno == EINTR) {
                continue;
            }
            LOG_ERROR("TCP服务端 select 失败: %s", strerror(errno));
            break;
        }

        if (ret == 0) {
            continue;
        }

        client_len = sizeof(client_addr);
        client_fd = accept(listen_fd, (struct sockaddr *)&client_addr, &client_len);
        if (client_fd < 0) {
            if (errno == EINTR) {
                continue;
            }
            if (errno == EAGAIN || errno == EWOULDBLOCK || errno == ECONNABORTED) {
                continue;
            }
            if (!tcp_server_running) {
                break;
            }
            LOG_ERROR("TCP服务端接受连接失败: %s", strerror(errno));
            continue;
        }

        if (!tcp_server_running) {
            close(client_fd);
            break;
        }

        pthread_mutex_lock(&tcp_state_mutex);
        if (tcp_client_active) {
            pthread_mutex_unlock(&tcp_state_mutex);
            close(client_fd);
            LOG_WARN("已有 WCS 客户端连接，拒绝新的客户端连接");
            continue;
        }
        pthread_mutex_unlock(&tcp_state_mutex);

        param = (tcp_thread_param_t *)malloc(sizeof(tcp_thread_param_t));
        if (param == NULL) {
            LOG_ERROR("TCP服务端线程参数分配失败");
            close(client_fd);
            continue;
        }

        param->client_fd = client_fd;
        memcpy(&param->client_addr, &client_addr, sizeof(client_addr));

        /* 登记客户端，保证 Stop 能看到并关闭它 */
        pthread_mutex_lock(&tcp_state_mutex);
        if (!tcp_server_running || tcp_client_active) {
            pthread_mutex_unlock(&tcp_state_mutex);
            free(param);
            close(client_fd);
            if (!tcp_server_running) {
                break;
            }
            LOG_WARN("已有 WCS 客户端连接，拒绝新的客户端连接");
            continue;
        }
        tcp_client_fd = client_fd;
        tcp_client_active = 1;
        pthread_mutex_unlock(&tcp_state_mutex);

        if (pthread_create(&tid, NULL, Wcs_Tcp_Client_Thread, param) != 0) {
            LOG_ERROR("TCP服务端线程创建失败");
            pthread_mutex_lock(&tcp_state_mutex);
            if (tcp_client_fd == client_fd) {
                tcp_client_fd = -1;
                tcp_client_active = 0;
            }
            pthread_cond_signal(&tcp_client_exit_cond);
            pthread_mutex_unlock(&tcp_state_mutex);
            free(param);
            close(client_fd);
            continue;
        }

        pthread_detach(tid);
    }

    LOG_INFO("TCP服务端 accept 线程退出\n");
}

void Tcp_Server_Stop(void)
{
    struct timespec ts;

    if (!tcp_server_running && tcp_server_fd < 0) {
        return;
    }

    tcp_server_running = 0;

    /* 唤醒客户端线程，避免它阻塞在 select/recv */
    pthread_mutex_lock(&tcp_state_mutex);
    if (tcp_client_fd >= 0) {
        shutdown(tcp_client_fd, SHUT_RDWR);
    }
    pthread_mutex_unlock(&tcp_state_mutex);

    /* 等 accept 线程退出（select 最多等待 ACCEPT_TIMEOUT_MS） */
    if (tcp_server_tid != 0) {
        pthread_join(tcp_server_tid, NULL);
        tcp_server_tid = 0;
    }

    /* 关闭监听端口，之后新客户端无法再连入 */
    if (tcp_server_fd >= 0) {
        close(tcp_server_fd);
        tcp_server_fd = -1;
    }

    /* 客户端线程是 detached，用条件变量等待其完成清理 */
    clock_gettime(CLOCK_REALTIME, &ts);
    ts.tv_sec += CLIENT_STOP_TIMEOUT_S;

    pthread_mutex_lock(&tcp_state_mutex);
    while (tcp_client_active) {
        if (pthread_cond_timedwait(&tcp_client_exit_cond, &tcp_state_mutex, &ts) == ETIMEDOUT) {
            LOG_ERROR("等待 TCP 客户端线程退出超时");
            break;
        }
    }

    if (!tcp_client_active && tcp_client_fd >= 0) {
        shutdown(tcp_client_fd, SHUT_RDWR);
        close(tcp_client_fd);
        tcp_client_fd = -1;
    }
    pthread_mutex_unlock(&tcp_state_mutex);

    LOG_INFO("TCP服务端已停止，监听和客户端连接均已关闭\n");
}

void *Tcp_Server_Thread(void *arg)
{
    (void)arg;

    Tcp_Server_Loop();

    return NULL;
}

int Tcp_Server_Init(void)
{
    pthread_t tid;

    if (tcp_server_running) {
        LOG_WARN("TCP服务端已启动，忽略重复初始化");
        return 0;
    }

    if (Tcp_Server_Start() < 0) {
        return -1;
    }

    /* 新的一代服务端，旧客户端线程据此退出，避免 Stop 超时后又被重新拉起 */
    pthread_mutex_lock(&tcp_state_mutex);
    tcp_server_generation++;
    pthread_mutex_unlock(&tcp_state_mutex);

    tid = 0;
    if (pthread_create(&tid, NULL, Tcp_Server_Thread, NULL) != 0) {
        LOG_ERROR("TCP服务端线程创建失败");
        Tcp_Server_Stop();
        return -1;
    }
    tcp_server_tid = tid;

    LOG_INFO("TCP服务端初始化完成\n");
    return 0;
}

int Tcp_Server_Send(unsigned char *buf, unsigned short len)
{
    LOG_INFO("TCP服务端发送: 长度=%d\n", len);

    return len;
}