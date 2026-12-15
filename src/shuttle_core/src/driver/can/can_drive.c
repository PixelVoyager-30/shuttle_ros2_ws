#include <stdio.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <sys/select.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <string.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <errno.h>
#include "can_drive.h"
#include <fcntl.h>
#include "stdlib.h"
#include "pthread.h"
#include <sys/time.h>
#include "can_motor.h"
#include "../../common/log.h"



/* 将CAN0波特率设置为500000 bps */
#define ip_cmd_set_params_can0  "sudo ip link set can0 type can bitrate 500000 triple-sampling on"
/* 打开CAN0 */
#define ip_cmd_open_can0            "sudo ifconfig can0 up"
/* 关闭CAN0 */
#define ip_cmd_Can_Close0           "sudo ifconfig can0 down"

/* 将CAN1波特率设置为500000 bps */
#define ip_cmd_set_params_can1  "sudo ip link set can1 type can bitrate 500000 triple-sampling on"
/* 打开CAN0 */
#define ip_cmd_open_can1            "sudo ifconfig can1 up"
/* 关闭CAN0 */
#define ip_cmd_Can_Close1           "sudo ifconfig can1 down"

/* CAN超时时间（秒） */
#define CAN_TIMEOUT_SEC 30

can_data_t CANS;
can_union_t Location;
can_union_t CAN_runZ_Data;
can_union_t CAN_runH_Data;
can_union_t CAN_jack_Data;

// 超时检测相关变量
static struct timeval last_zrun_time = {0, 0};
static struct timeval last_jack_time = {0, 0};
static int zrun_timeout_flag = 0;
static int jack_timeout_flag = 0;

static struct timeval last_print_time = {0, 0};

// CAN接收线程句柄
static pthread_t can_recv_thread_id = 0;
// 线程运行标志
static volatile int can_thread_running = 0;
// CAN设备文件描述符
int can0_drive_fd = -1;
int can1_drive_fd = -1;
//读写锁
pthread_rwlock_t can_rwlock;


/**
 * @brief CAN0初始化函数
 * @return 成功返回初始化后的socket描述符，失败返回-1
 */
static int Can0_Init(void)
{
    struct sockaddr_can addr;
    struct ifreq ifr;
    int sock_fd = -1;
    int ret;

    //通过system调用ip命令设置CAN波特率
    ret = system(ip_cmd_Can_Close0);
    if (ret == -1 || WEXITSTATUS(ret) != 0) {
        fprintf(stderr, "can_drive.c: Failed to close can0\n");
    }

    ret = system(ip_cmd_set_params_can0);
    if (ret == -1 || WEXITSTATUS(ret) != 0) {
        fprintf(stderr, "can_drive.c: Failed to set can0 parameters\n");
        return -1;
    }

    ret = system(ip_cmd_open_can0);
    if (ret == -1 || WEXITSTATUS(ret) != 0) {
        fprintf(stderr, "can_drive.c: Failed to open can0\n");
        return -1;
    }

    //创建套接口 sock_fd
    sock_fd = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (sock_fd < 0) {
        perror("can_drive.c: Can0_Init socket error");
        return -1;
    }

    //将套接字与 can0 绑定
    strncpy(ifr.ifr_name, "can0", IFNAMSIZ - 1);
    ifr.ifr_name[IFNAMSIZ - 1] = '\0';

    ifr.ifr_ifindex = if_nametoindex(ifr.ifr_name);
    if (ifr.ifr_ifindex == 0) {
        perror("can_drive.c: Failed to get can0 interface index");
        close(sock_fd);
        return -1;
    }

    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;

    if (bind(sock_fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        perror("can_drive.c: Can0_Init bind error");
        close(sock_fd);
        return -1;
    }

    //设置read()和write()函数设置为阻塞方式（默认模式）
    int flags = fcntl(sock_fd, F_GETFL);
    if (flags == -1) {
        perror("can_drive.c: Can0_Init fcntl F_GETFL error");
        close(sock_fd);
        return -1;
    }

    // 移除O_NONBLOCK标志，设置为阻塞模式
    if (fcntl(sock_fd, F_SETFL, flags & ~O_NONBLOCK) == -1) {
        perror("can_drive.c: Can0_Init fcntl F_SETFL error");
        close(sock_fd);
        return -1;
    }

    LOG_DEBUG("can_drive.c: CAN0 initialized (blocking mode), fd=%d\n", sock_fd);
    return sock_fd;
}
/**
 * @brief CAN1初始化函数
 * @return 成功返回初始化后的socket描述符，失败返回-1
 */
static int Can1_Init(void)
{
    struct sockaddr_can addr;
    struct ifreq ifr;
    int sock_fd = -1;
    int ret;

    //通过system调用ip命令设置CAN波特率
    ret = system(ip_cmd_Can_Close1);
    if (ret == -1 || WEXITSTATUS(ret) != 0) {
        fprintf(stderr, "can_drive.c: Failed to close can1\n");
    }

    ret = system(ip_cmd_set_params_can1);
    if (ret == -1 || WEXITSTATUS(ret) != 0) {
        fprintf(stderr, "can_drive.c: Failed to set can1 parameters\n");
        return -1;
    }

    ret = system(ip_cmd_open_can1);
    if (ret == -1 || WEXITSTATUS(ret) != 0) {
        fprintf(stderr, "can_drive.c: Failed to open can1\n");
        return -1;
    }

    //创建套接口 sock_fd
    sock_fd = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (sock_fd < 0) {
        perror("can_drive.c: Can1_Init socket error");
        return -1;
    }

    //将套接字与 can1 绑定
    strncpy(ifr.ifr_name, "can1", IFNAMSIZ - 1);
    ifr.ifr_name[IFNAMSIZ - 1] = '\0';

    ifr.ifr_ifindex = if_nametoindex(ifr.ifr_name);
    if (ifr.ifr_ifindex == 0) {
        perror("can_drive.c: Failed to get can1 interface index");
        close(sock_fd);
        return -1;
    }

    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;

    if (bind(sock_fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        perror("can_drive.c: Can1_Init bind error");
        close(sock_fd);
        return -1;
    }

    //设置read()和write()函数设置为阻塞方式（默认模式）
    int flags = fcntl(sock_fd, F_GETFL);
    if (flags == -1) {
        perror("can_drive.c: Can1_Init fcntl F_GETFL error");
        close(sock_fd);
        return -1;
    }

    // 移除O_NONBLOCK标志，设置为阻塞模式
    if (fcntl(sock_fd, F_SETFL, flags & ~O_NONBLOCK) == -1) {
        perror("can_drive.c: Can1_Init fcntl F_SETFL error");
        close(sock_fd);
        return -1;
    }

    LOG_INFO("can_drive.c: CAN1 initialized (blocking mode), fd=%d\n", sock_fd);
    return sock_fd;
}

/**
 * @brief 关闭CAN0设备
 */    
static void Can_Close0(void)
{
    // 1. 关闭socket文件描述符
    if (can0_drive_fd >= 0) {
        close(can0_drive_fd);
        can0_drive_fd = -1;
        LOG_INFO("can_drive.c: CAN0 socket closed\n");
    }

    // 2. 关闭CAN0网络接口
    int ret = system(ip_cmd_Can_Close0);
    if (ret == -1 || WEXITSTATUS(ret) != 0) {
        fprintf(stderr, "can_drive.c: Failed to close can0 interface\n");
    } else {
        LOG_INFO("can_drive.c: CAN0 interface down\n");
    }
}

/**
 * @brief 关闭CAN1设备
 */
static void Can_Close1(void)
{
    // 1. 关闭socket文件描述符
    if (can1_drive_fd >= 0) {
        close(can1_drive_fd);
        can1_drive_fd = -1;
        LOG_INFO("can_drive.c: CAN1 socket closed\n");
    }

    // 2. 关闭CAN1网络接口
    int ret = system(ip_cmd_Can_Close1);
    if (ret == -1 || WEXITSTATUS(ret) != 0) {
        fprintf(stderr, "can_drive.c: Failed to close can1 interface\n");
    } else {
        LOG_INFO("can_drive.c: CAN1 interface down\n");
    }
}

/**
 * @brief 接收数据（阻塞模式）
 * @param fd-打开的设备文件描述符
 * @return  0-读取出错
 *          ret-读到的数据长度
 */
static unsigned char Can_Recv_Msg(int fd)
{
    int ret_bytes, i;
    struct can_frame frame;

    // 参数校验：文件描述符必须有效
    if (fd < 0) {
        fprintf(stderr, "can_drive.c: Can_Recv_Msg error - invalid fd: %d\n", fd);
        return 0;
    }

    // 阻塞模式下，read()会一直等待直到有数据到达
    ret_bytes = read(fd, &frame, sizeof(frame));

    if (ret_bytes > 0)
    {
        // 校验读取的数据长度是否完整（CAN标准帧固定为16字节）
        if (ret_bytes != sizeof(struct can_frame)) {
            fprintf(stderr, "can_drive.c: Can_Recv_Msg warning - partial read: %d bytes (expected %d)\n",
                    ret_bytes, (int)sizeof(struct can_frame));
        }

        // 校验DLC字段的有效性（0-8）
        if (frame.can_dlc > 8) {
            fprintf(stderr, "can_drive.c: Can_Recv_Msg error - invalid DLC: %d\n", frame.can_dlc);
            return 0;
        }

        // 加写锁保护数据更新
        if (pthread_rwlock_wrlock(&can_rwlock) != 0) {
            fprintf(stderr, "can_drive.c: Failed to lock write lock in Can_Recv_Msg\n");
            return 0;
        }

        switch(frame.can_id)
        {
            case 0x180+Zrun_ID: //TPDO  直行 位移+错误代码+扭矩
                CANS.Zruncomm=0;
                // 更新直行电机数据接收时间戳
                gettimeofday(&last_zrun_time, NULL);
                zrun_timeout_flag = 0;

                for(i=0;i<4;i++)
                {
                    CAN_runZ_Data.buf[i] = frame.data[i]; //接收位置数据放入联合体
                }
                // CANS.Zrun = CAN_runZ_Data.s * CAN_run_KZ / 10000.0f; //CAN_run_K  //FlashInfo.pos_k  //RamData.flex_K
                // CANS.Hrun = CAN_runZ_Data.s * CAN_run_KH / 10000.0f; // adding for jiaxing  pallet car
                CANS.Zrun = CAN_runZ_Data.s * CAN_run_KZ / RUJing_pulse; //CAN_run_K  //FlashInfo.pos_k  //RamData.flex_K
                CANS.Hrun = CAN_runZ_Data.s * CAN_run_KH / RUJing_pulse; // adding for jiaxing  pallet car


                CANS.Zrunalarm = (frame.data[5]<<8 | frame.data[4]);
                // CANS.ZrunT=(unsigned short )(frame.data[7]<<8)|(frame.data[6]);//扭矩高位在后
                // if(CANS.ZrunT&0x8000)
                // {
                //     CANS.ZrunT=0-CANS.ZrunT;
                // }
                break;

            case 0x280+Zrun_ID: //TPDO  直行速度
                CANS.ZrunV=(unsigned short)(frame.data[1]<<8)|(frame.data[0]);
                // if(CANS.ZrunV&0x8000)
                // {
                //     CANS.ZrunV=0-CANS.ZrunV;
                // }
                break;

            case 0x280+Jack_ID: //TPDO  顶升速度
                CANS.JackV=(unsigned short)(frame.data[1]<<8)|(frame.data[0]);//脉冲/秒
                // if(CANS.JackV&0x8000)
                // {
                //     CANS.JackV=0-CANS.JackV;
                // }
                break;

            case 0x180+Jack_ID:  //TPDO 顶升 位移+错误代码
                CANS.Jackcomm=0;
                // 更新顶升电机数据接收时间戳
                gettimeofday(&last_jack_time, NULL);
                jack_timeout_flag = 0;
                for(i = 0; i < 4; i++)
                {
                    CAN_jack_Data.buf[i] = frame.data[i]; //接收位置数据放入联合体
                }
                // 打印原始字节和解析后的值
//                    LOG_INFO("[CAN接收] ID:0x%03X, 原始数据: [%02X %02X %02X %02X], 解析后int:%d, Jack:%.2f\n",
//                           frame.can_id, frame.data[0], frame.data[1], frame.data[2], frame.data[3], CAN_jack_Data.s, CANS.Jack);
                CANS.Jack = CAN_jack_Data.s; //CAN_run_K  //FlashInfo.pos_k  //RamData.flex_K
                CANS.Jackalarm = (frame.data[5]<<8 | frame.data[4]);
                break;

            case 0x380+Zrun_ID: //直行--雷赛电机状态上报 、bit10-目标位置到

                if(frame.data[1]&0x02) //使能
                {
                    CANS.Zrunenable=1;
                }else{
                    CANS.Zrunenable=0;
                }

                if(frame.data[1]&0x04) //目标位置到
                {
                    CANS.ReachPosition = 1;
                }else
                {
                    CANS.ReachPosition = 0;
                }
                break;

            case 0x380+Jack_ID: //顶升前--雷赛电机状态上报
                if(frame.data[1]&0x02)
                {
                    CANS.Jackenable=1;
                }else{
                    CANS.Jackenable=0;
                }
                if(frame.data[1]&0x04)
                {
                    CANS.JackReachPosition=1;
                }else
                {
                    CANS.JackReachPosition=0;
                }
                break;

            default:
                break;
        }
        // 解写锁
        pthread_rwlock_unlock(&can_rwlock);

        return ret_bytes;
    }
    else if (ret_bytes < 0)
    {
        // 读取错误
        perror("can_drive.c: Can_Recv_Msg read error");
        return 0;
    }
    else
    {
        // ret_bytes == 0，连接关闭
        fprintf(stderr, "can_drive.c: Can_Recv_Msg connection closed\n");
        return 0;
    }
}



/**
 * @brief 停止CAN接收线程
 * @return 0-成功，-1-失败
 *
 * 该函数停止CAN接收线程并等待线程退出。
 */
static int Stop_Can_Thread(void)
{
    if (!can_thread_running) {
        fprintf(stderr, "can_drive.c: Stop_Can_Thread warning - thread not running\n");
        return -1;
    }

    // 设置停止标志
    can_thread_running = 0;

    // 等待线程退出
    if (pthread_join(can_recv_thread_id, NULL) != 0) {
        perror("can_drive.c: Stop_Can_Thread - pthread_join error");
        return -1;
    }

    can_recv_thread_id = 0;
    LOG_INFO("can_drive.c: CAN receive thread stopped successfully\n");

    return 0;
}

/**
 * @brief CAN数据接收线程函数
 * @param argv - 线程参数
 * @return NULL
 *
 * 该函数在一个独立的线程中持续运行，使用select()多路复用
 * 同时监控CAN0和CAN1，哪个有数据就读哪个。
 */
static void* thread_Can_Recv_Msg(void *argv)
{
    int frame_count = 0;
    int max_fd = 0;

    LOG_INFO("can_drive.c: CAN receive thread started\n");

    // 计算最大fd
    if (can0_drive_fd >= 0) {
        max_fd = can0_drive_fd;
    }
    if (can1_drive_fd >= 0 && can1_drive_fd > max_fd) {
        max_fd = can1_drive_fd;
    }

    // 使用select()多路复用，同时监控CAN0和CAN1
    while(can_thread_running)
    {
        struct timeval current_time;
        long time_diff_ms;

        // 初始化fd_set（每次循环必须重新初始化，因为select()会修改fd_set）
        fd_set read_fds;
        FD_ZERO(&read_fds);

        // 添加需要监控的fd
        if (can0_drive_fd >= 0) {
            FD_SET(can0_drive_fd, &read_fds);
        }

        if (can1_drive_fd >= 0) {
            FD_SET(can1_drive_fd, &read_fds);
        }

        // 检查是否有有效的fd
        if (max_fd == 0) {
            fprintf(stderr, "can_drive.c: No valid CAN fd, thread sleeping...\n");
            usleep(100000); // 没有有效fd时，休眠100ms
            continue;
        }

        // 设置select超时时间为100ms，用于周期性检查超时
        struct timeval timeout;
        timeout.tv_sec = 0;
        timeout.tv_usec = 100000; // 100ms

        // 使用select()阻塞等待任意一个fd有数据
        int ret_select = select(max_fd + 1, &read_fds, NULL, NULL, &timeout);

        if (ret_select < 0) {
            // select()错误
            perror("can_drive.c: select() error");
            if (errno == EINTR) {
                // 被信号中断，继续循环
                continue;
            }
            // 其他错误，退出线程
            break;
        }
        else if (ret_select == 0) {
            // 超时（每100ms检查一次超时状态）
        }

        // 检查CAN0是否可读
        if (can0_drive_fd >= 0 && FD_ISSET(can0_drive_fd, &read_fds)) {
            frame_count = Can_Recv_Msg(can0_drive_fd);
            if (frame_count == 0) {
                fprintf(stderr, "can_drive.c: CAN0 read error\n");
                // 继续处理CAN1，不立即退出
            }
        }

        // 检查CAN1是否可读
        if (can1_drive_fd >= 0 && FD_ISSET(can1_drive_fd, &read_fds)) {
            frame_count = Can_Recv_Msg(can1_drive_fd);
            if (frame_count == 0) {
                fprintf(stderr, "can_drive.c: CAN1 read error\n");
                // 继续处理，不立即退出
            }
        }

        // 检查超时状态
        gettimeofday(&current_time, NULL);

        // 检查直行电机超时
        if (last_zrun_time.tv_sec != 0) {
            time_diff_ms = (current_time.tv_sec - last_zrun_time.tv_sec) * 1000 +
                          (current_time.tv_usec - last_zrun_time.tv_usec) / 1000;

            if (time_diff_ms > CAN_TIMEOUT_SEC * 1000 && !zrun_timeout_flag) {
                // 超时30秒，置位Zruncomm
                pthread_rwlock_wrlock(&can_rwlock);
                CANS.Zruncomm = 1;
                zrun_timeout_flag = 1;
                pthread_rwlock_unlock(&can_rwlock);
                fprintf(stderr, "can_drive.c: Zrun motor timeout (30s), Zruncomm set to 1\n");
            }
        }

        // 检查顶升电机超时
        if (last_jack_time.tv_sec != 0) {
            time_diff_ms = (current_time.tv_sec - last_jack_time.tv_sec) * 1000 +
                          (current_time.tv_usec - last_jack_time.tv_usec) / 1000;

            if (time_diff_ms > CAN_TIMEOUT_SEC * 1000 && !jack_timeout_flag) {
                // 超时30秒，置位Jackcomm
                pthread_rwlock_wrlock(&can_rwlock);
                CANS.Jackcomm = 1;
                jack_timeout_flag = 1;
                pthread_rwlock_unlock(&can_rwlock);
                fprintf(stderr, "can_drive.c: Jack motor timeout (30s), Jackcomm set to 1\n");
            }
        }
    }

    printf("can_drive.c: CAN receive thread stopped\n");
    return NULL;
}


/**
 * @brief 创建CAN接收线程
 * @return 0-成功，-1-失败
 *
 * 该函数创建一个独立线程来接收CAN0和CAN1的数据。
 * 线程会阻塞式读取CAN数据，直到调用Stop_Can_Thread()。
 */
static int Create_Can_Thread(void)
{
    // 参数校验：确保CAN接口已初始化
    if (can0_drive_fd < 0 && can1_drive_fd < 0) {
        fprintf(stderr, "can_drive.c: Create_Can_Thread error - no valid CAN fd available\n");
        return -1;
    }

    // 防止重复创建线程
    if (can_thread_running) {
        fprintf(stderr, "can_drive.c: Create_Can_Thread warning - thread already running\n");
        return -1;
    }

    // 设置线程运行标志
    can_thread_running = 1;

    // 创建接收线程
    if (pthread_create(&can_recv_thread_id, NULL, thread_Can_Recv_Msg, NULL) != 0) {
        perror("can_drive.c: Create_Can_Thread - pthread_create error");
        can_thread_running = 0;
        return -1;
    }

    LOG_INFO("can_drive.c: CAN receive thread created successfully (thread_id=%lu)\n",
           (unsigned long)can_recv_thread_id);

    return 0;
}





////////////////////////////////////对外接口///////////////////////////////////////////////

/**
 * @brief 初始化can
 * 
 * @return int 0:成功 -1:失败
 */
/**
 * @brief 初始化CAN0和CAN1总线
 * @param chose_init_can 0-初始化CAN0，1-初始化CAN1，2-初始化CAN0和CAN1
 * @return 0-初始化成功，-1-初始化失败
 *
 * 该函数会按顺序初始化读写锁、指定的CAN接口。
 * 如果任一初始化失败，会清理已分配的资源。
 */
int Can_Init(char chose_init_can)
{
    // 参数校验
    if (chose_init_can < 0 || chose_init_can > 2) {
        fprintf(stderr, "can_drive.c: Can_Init error - invalid parameter: %d (must be 0, 1, or 2)\n", chose_init_can);
        return -1;
    }

    // 1. 首先初始化读写锁（在CAN初始化之前）
    static int rwlock_initialized = 0;
    if (!rwlock_initialized) {
        if (pthread_rwlock_init(&can_rwlock, NULL) != 0) {
            perror("can_drive.c: Can_Init - Failed to init rwlock");
            return -1;
        }
        rwlock_initialized = 1;
    }

    // 2. 初始化超时检测相关变量
    memset(&last_zrun_time, 0, sizeof(last_zrun_time));
    memset(&last_jack_time, 0, sizeof(last_jack_time));
    zrun_timeout_flag = 0;
    jack_timeout_flag = 0;

    LOG_INFO("can_drive.c: Timeout detection initialized (30s)\n");
    

    // 2. 根据参数初始化对应的CAN接口
    switch(chose_init_can)
    {
        case 0:  // 仅初始化CAN0
            can0_drive_fd = Can0_Init();
            if (can0_drive_fd == -1) {
                fprintf(stderr, "can_drive.c: Can_Init failed to initialize CAN0\n");
                pthread_rwlock_destroy(&can_rwlock);
                return -1;
            }
            LOG_INFO("can_drive.c: CAN0 (fd=%d) initialized successfully\n", can0_drive_fd);
            break;

        case 1:  // 仅初始化CAN1
            can1_drive_fd = Can1_Init();
            if (can1_drive_fd == -1) {
                fprintf(stderr, "can_drive.c: Can_Init failed to initialize CAN1\n");
                pthread_rwlock_destroy(&can_rwlock);
                return -1;
            }
            LOG_INFO("can_drive.c: CAN1 (fd=%d) initialized successfully\n", can1_drive_fd);
            break;

        case 2:  // 同时初始化CAN0和CAN1
            // 先初始化CAN0
            can0_drive_fd = Can0_Init();
            if (can0_drive_fd == -1) {
                fprintf(stderr, "can_drive.c: Can_Init failed to initialize CAN0\n");
                pthread_rwlock_destroy(&can_rwlock);
                return -1;
            }

            // 再初始化CAN1
            can1_drive_fd = Can1_Init();
            if (can1_drive_fd == -1) {
                fprintf(stderr, "can_drive.c: Can_Init failed to initialize CAN1\n");
                // 清理CAN0资源和读写锁
                close(can0_drive_fd);
                can0_drive_fd = -1;
                system(ip_cmd_Can_Close0);
                pthread_rwlock_destroy(&can_rwlock);
                return -1;
            }

            LOG_INFO("can_drive.c: CAN0 (fd=%d) and CAN1 (fd=%d) initialized successfully\n",
                   can0_drive_fd, can1_drive_fd);
            break;

        default:
            // 理论上不会执行到这里，因为前面已经做了参数校验
            fprintf(stderr, "can_drive.c: Can_Init error - unreachable code\n");
            pthread_rwlock_destroy(&can_rwlock);
            return -1;
    }

    // 3. 创建线程处理CAN通信
    if (Create_Can_Thread() != 0) {
        fprintf(stderr, "can_drive.c: Failed to create CAN communication thread\n");
        Can_Close();
        return -1;
    }

    return 0;
}

/**
 * @brief 关闭CAN0和CAN1并释放资源
 *
 * 该函数会停止接收线程、关闭socket文件描述符、关闭CAN网络接口，
 * 并销毁读写锁。
 */
void Can_Close(void)
{
    // 1. 停止CAN接收线程
    if (can_thread_running) {
        Stop_Can_Thread();
    }

    // 2. 关闭CAN0
    if (can0_drive_fd >= 0) {
        close(can0_drive_fd);
        can0_drive_fd = -1;
        LOG_INFO("can_drive.c: CAN0 socket closed\n");
    }

    // 3. 关闭CAN0网络接口
    system(ip_cmd_Can_Close0);

    // 4. 关闭CAN1
    if (can1_drive_fd >= 0) {
        close(can1_drive_fd);
        can1_drive_fd = -1;
        LOG_INFO("can_drive.c: CAN1 socket closed\n");
    }

    // 5. 关闭CAN1网络接口
    system(ip_cmd_Can_Close1);

    // 6. 销毁读写锁
    if (pthread_rwlock_destroy(&can_rwlock) != 0) {
        fprintf(stderr, "can_drive.c: Failed to destroy rwlock\n");
    } else {
        LOG_INFO("can_drive.c: Read-write lock destroyed\n");
    }

    LOG_INFO("can_drive.c: CAN system deinitialized\n");
}

/**
 * @brief CAN0发送数据
 * @param id - 目标设备的CAN ID
 * @param msg - 待发送的数据数组（最大8字节，符合CAN标准帧格式）
 * @param len - 发送数据的长度（1-8字节）
 * @return 0-发送成功，1-发送失败
 */
unsigned char Can0_Send_Msg(int id, unsigned char* msg, unsigned char len)
{
    // 参数校验
    if (msg == NULL) {
        fprintf(stderr, "can_drive.c: Can0_Send_Msg error - msg is NULL\n");
        return 1;
    }

    if (len == 0 || len > 8) {
        fprintf(stderr, "can_drive.c: Can0_Send_Msg error - invalid length: %d (must be 1-8)\n", len);
        return 1;
    }

    if (can0_drive_fd <= 0) {
        fprintf(stderr, "can_drive.c: Can0_Send_Msg error - invalid can0 fd: %d\n", can0_drive_fd);
        return 1;
    }

    int ret_bytes;
    struct can_frame frame;

    // 填充CAN帧
    frame.can_id = id;
    frame.can_dlc = len;
    memcpy(frame.data, msg, len);

    // 发送CAN帧
    ret_bytes = write(can0_drive_fd, &frame, sizeof(frame));

    // 校验发送结果
    if (ret_bytes < 0) {
//        perror("can_drive.c: Can0_Send_Msg write error");
        return 1;
    }

    // CAN标准帧固定为16字节（包含ID 4字节 + DLC 1字节 + 数据 8字节 + 填充）
    if (ret_bytes != sizeof(struct can_frame)) {
        fprintf(stderr, "can_drive.c: Can0_Send_Msg partial write - expected %d bytes, got %d bytes\n",
                (int)sizeof(struct can_frame), ret_bytes);
        return 1;
    }

    return 0;
}

/**
 * @brief CAN发送数据（通用函数，支持任意CAN接口）
 * @param fd - CAN socket文件描述符
 * @param id - 目标设备的CAN ID
 * @param msg - 待发送的数据数组（最大8字节，符合CAN标准帧格式）
 * @param len - 发送数据的长度（1-8字节）
 * @return 0-发送成功，1-发送失败
 */
unsigned char Can1_Send_Msg(int fd, int id, unsigned char* msg, unsigned char len)
{
    // 参数校验
    if (msg == NULL) {
        fprintf(stderr, "can_drive.c: Can1_Send_Msg error - msg is NULL\n");
        return 1;
    }

    if (len == 0 || len > 8) {
        fprintf(stderr, "can_drive.c: Can1_Send_Msg error - invalid length: %d (must be 1-8)\n", len);
        return 1;
    }

    if (can1_drive_fd <= 0) {
        fprintf(stderr, "can_drive.c: Can1_Send_Msg error - invalid can1 fd: %d\n", can0_drive_fd);
        return 1;
    }

    int ret_bytes;
    struct can_frame frame;

    // 填充CAN帧
    frame.can_id = id;
    frame.can_dlc = len;
    memcpy(frame.data, msg, len);

    // 发送CAN帧
    ret_bytes = write(can1_drive_fd, &frame, sizeof(frame));

    // 校验发送结果
    if (ret_bytes < 0) {
        perror("can_drive.c: Can1_Send_Msg write error");
        return 1;
    }

    // CAN标准帧固定为16字节（包含ID 4字节 + DLC 1字节 + 数据 8字节 + 填充）
    if (ret_bytes != sizeof(struct can_frame)) {
        fprintf(stderr, "can_drive.c: Can1_Send_Msg partial write - expected %d bytes, got %d bytes\n",
                (int)sizeof(struct can_frame), ret_bytes);
        return 1;
    }

    return 0;
}

/**
 * @brief CAN发送数据（通用函数，支持任意CAN接口）
 * @param fd - CAN socket文件描述符
 * @param id - 目标设备的CAN ID
 * @param msg - 待发送的数据数组（最大8字节，符合CAN标准帧格式）
 * @param len - 发送数据的长度（1-8字节）
 * @return 0-发送成功，1-发送失败
 */
unsigned char Can_Send_Msg(int fd, int id, unsigned char* msg, unsigned char len)
{
    // 参数校验
    if (fd <= 0) {
        fprintf(stderr, "can_drive.c: Can_Send_Msg error - invalid fd: %d\n", fd);
        return 1;
    }

    if (msg == NULL) {
        fprintf(stderr, "can_drive.c: Can_Send_Msg error - msg is NULL\n");
        return 1;
    }

    if (len == 0 || len > 8) {
        fprintf(stderr, "can_drive.c: Can_Send_Msg error - invalid length: %d (must be 1-8)\n", len);
        return 1;
    }

    int ret_bytes;
    struct can_frame frame;

    // 填充CAN帧
    frame.can_id = id;
    frame.can_dlc = len;
    memcpy(frame.data, msg, len);

    // 发送CAN帧
    ret_bytes = write(fd, &frame, sizeof(frame));

    // 校验发送结果
    if (ret_bytes < 0) {
        perror("can_drive.c: Can_Send_Msg write error");
        return 1;
    }

    // CAN标准帧固定为16字节（包含ID 4字节 + DLC 1字节 + 数据 8字节 + 填充）
    if (ret_bytes != sizeof(struct can_frame)) {
        fprintf(stderr, "can_drive.c: Can_Send_Msg partial write - expected %d bytes, got %d bytes\n",
                (int)sizeof(struct can_frame), ret_bytes);
        return 1;
    }

    return 0;
}



/**
 * @brief 获取CAN数据
 * @param data - 输出参数，用于存储CAN数据
 * @return 0-成功，-1-失败
 */
int Get_Can_Data(can_data_t *data)
{
    // 参数校验
    if (data == NULL) {
        fprintf(stderr, "can_drive.c: get_can_data error - data is NULL\n");
        return -1;
    }

    // 加读锁
    if (pthread_rwlock_rdlock(&can_rwlock) != 0) {
        fprintf(stderr, "can_drive.c: Failed to lock read lock in get_can_data\n");
        memset(data, 0, sizeof(can_data_t));
        return -1;
    }

    *data = CANS;

    // 解读锁
    pthread_rwlock_unlock(&can_rwlock);

    return 0;
}





/**
 * @brief CAN数据测试函数（用于调试）
 * @param chose_init_can 0-初始化CAN0，1-初始化CAN1，2-初始化CAN0和CAN1
 *
 * 该函数初始化CAN系统并持续打印CAN数据。
 */
void main_Can_Test(char chose_init_can)
{
    can_data_t can_data;
    int ret;
    struct timeval current_time;
    static struct timeval last_print_time = {0, 0};
    long time_diff_ms;

    LOG_INFO("can_drive.c: ===== CAN Data Test Start =====\n");

    // 初始化CAN系统
    ret = Can_Init(chose_init_can);
    if (ret != 0) {
        fprintf(stderr, "can_drive.c: main_Can_Test - Can_Init failed\n");
        return;
    }

    printf("can_drive.c: Reading CAN data...\n");
    printf("Zrun | Hrun | ZrunV | JackV | ZrunEn | JackEn | ReachPos | JackReach | ZrunAlm | JackAlm\n");
    printf("-----|------|-------|-------|--------|--------|----------|-----------|---------|----------\n");

    // 持续读取并打印CAN数据
    while (1) {
        ret =Get_Can_Data(&can_data);
        if (ret == 0) {
            // 每200ms打印一次数据
            gettimeofday(&current_time, NULL);
            time_diff_ms = (current_time.tv_sec - last_print_time.tv_sec) * 1000 +
                          (current_time.tv_usec - last_print_time.tv_usec) / 1000;

            if (time_diff_ms >= 1000 || last_print_time.tv_sec == 0) {
                printf("%5.2f | %4.2f | %5d | %5d | %6d | %6d | %8d | %9d | %7d | %8d\n",
                       can_data.Zrun,
                       can_data.Hrun,
                       can_data.ZrunV,
                       can_data.JackV,
                       can_data.Zrunenable,
                       can_data.Jackenable,
                       can_data.ReachPosition,
                       can_data.JackReachPosition,
                       can_data.Zrunalarm,
                       can_data.Jackalarm);

                last_print_time = current_time;
            }
        } else {
            fprintf(stderr, "can_drive.c: main_Can_Test - Failed to get CAN data\n");
        }

        usleep(10000); // 10ms
    }

    // 清理资源（实际上不会执行到这里，因为上面是无限循环）
    Can_Close();
}



//int main()
//{
//    main_Can_Test(2);
//    return 0;
//}