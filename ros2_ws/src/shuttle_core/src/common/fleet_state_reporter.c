#include "fleet_state_reporter.h"

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <pthread.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include "log.h"
#include "typestr.h"

// 主循环 50ms，每 2 个周期发送一次（约 10Hz）
#define FLEET_REPORT_DIVIDER 2u

static int g_fleet_udp_fd = -1;
static struct sockaddr_in g_fleet_dst_addr;
static unsigned int g_fleet_tick_cnt = 0;

// 本地规划器写入的完整折线关键点缓存（拐弯换向停顿期间保持不断裂）
static pthread_mutex_t g_planned_path_mutex = PTHREAD_MUTEX_INITIALIZER;
static ShuttleLocalPathPoint g_planned_waypoints[SHUTTLE_LOCAL_STATE_MAX_WAYPOINTS];
static uint8_t g_planned_waypoint_count = 0u;
static uint8_t g_planned_task_source = SHUTTLE_TASK_SOURCE_NONE;

static uint64_t get_utc_time_ms(void)
{
    struct timeval tv;
    if (gettimeofday(&tv, NULL) != 0) {
        return 0u;
    }
    return (uint64_t)tv.tv_sec * 1000u + (uint64_t)(tv.tv_usec / 1000);
}

// 判断当前电机状态是否属于“直行/横行移动中”（不包含举升、停车等动作）
static int is_travel_run_begin(unsigned char rb)
{
    return (rb == order_run_front_check1 ||
            rb == order_elevator_check ||
            rb == order_run_front_check2 ||
            rb == order_run_front ||
            rb == order_run_front_zero ||
            rb == order_run_Cross_check1 ||
            rb == order_run_Cross_check2 ||
            rb == order_run_Cross ||
            rb == order_run_Cross_zero);
}

static int is_valid_point(unsigned char x, unsigned char y, unsigned char z)
{
    return (x != 0u || y != 0u || z != 0u);
}

int Fleet_Reporter_Init(void)
{
    if (g_fleet_udp_fd >= 0) {
        return 0;
    }

    // 优先从环境变量读取上报地址和端口，便于 launch 统一配置；未设置则走默认 127.0.0.1:5002
    const char *host = getenv("SHUTTLE_FLEET_UDP_HOST");
    if (host == NULL || host[0] == '\0') {
        host = SHUTTLE_LOCAL_STATE_HOST;
    }

    int port = SHUTTLE_LOCAL_STATE_UDP_PORT;
    const char *port_env = getenv("SHUTTLE_FLEET_UDP_PORT");
    if (port_env != NULL && port_env[0] != '\0') {
        int parsed = atoi(port_env);
        if (parsed > 0 && parsed <= 65535) {
            port = parsed;
        }
    }

    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        LOG_WARN("[fleet_reporter] 创建 UDP socket 失败: %s", strerror(errno));
        return -1;
    }

    // 设为非阻塞模式，确保 ROS 2 节点未启动或接收慢时绝不卡住底盘 50ms 主循环
    int flags = fcntl(fd, F_GETFL, 0);
    if (flags >= 0) {
        (void)fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    }

    memset(&g_fleet_dst_addr, 0, sizeof(g_fleet_dst_addr));
    g_fleet_dst_addr.sin_family = AF_INET;
    g_fleet_dst_addr.sin_port = htons((uint16_t)port);
    if (inet_pton(AF_INET, host, &g_fleet_dst_addr.sin_addr) != 1) {
        LOG_WARN("[fleet_reporter] 目标地址非法: %s", host);
        close(fd);
        return -1;
    }

    g_fleet_udp_fd = fd;
    g_fleet_tick_cnt = 0;
    LOG_INFO("[fleet_reporter] 已启用本机状态上报 -> %s:%d", host, port);
    return 0;
}

void Fleet_Reporter_SetPlannedPath(const ShuttleLocalPathPoint *points,
                                   size_t count,
                                   uint8_t task_source)
{
    ShuttleLocalPathPoint filtered[SHUTTLE_LOCAL_STATE_MAX_WAYPOINTS];
    size_t out_count = 0u;

    if (points != NULL && count >= 2u) {
        // 先过滤非法点并合并相邻重复点；超长时保留前 MAX-1 点与最后一个有效终点
        ShuttleLocalPathPoint last_valid = {0, 0, 0};
        int has_last_valid = 0;
        for (size_t i = 0u; i < count; ++i) {
            ShuttleLocalPathPoint pt = points[i];
            if (!is_valid_point(pt.x, pt.y, pt.z)) {
                continue;
            }
            if (has_last_valid &&
                pt.x == last_valid.x && pt.y == last_valid.y && pt.z == last_valid.z) {
                continue;
            }
            last_valid = pt;
            has_last_valid = 1;
            if (out_count < SHUTTLE_LOCAL_STATE_MAX_WAYPOINTS) {
                filtered[out_count++] = pt;
            } else {
                filtered[SHUTTLE_LOCAL_STATE_MAX_WAYPOINTS - 1u] = pt;
            }
        }
    }

    // 有效点不足 2 个或首尾重合时视为无轨迹
    if (out_count < 2u ||
        (filtered[0].x == filtered[out_count - 1u].x &&
         filtered[0].y == filtered[out_count - 1u].y &&
         filtered[0].z == filtered[out_count - 1u].z)) {
        Fleet_Reporter_ClearPlannedPath();
        return;
    }

    uint8_t src = (task_source == SHUTTLE_TASK_SOURCE_PES ||
                   task_source == SHUTTLE_TASK_SOURCE_SELF)
                      ? task_source
                      : SHUTTLE_TASK_SOURCE_SELF;

    pthread_mutex_lock(&g_planned_path_mutex);
    memset(g_planned_waypoints, 0, sizeof(g_planned_waypoints));
    memcpy(g_planned_waypoints, filtered, out_count * sizeof(ShuttleLocalPathPoint));
    g_planned_waypoint_count = (uint8_t)out_count;
    g_planned_task_source = src;
    pthread_mutex_unlock(&g_planned_path_mutex);
}

void Fleet_Reporter_ClearPlannedPath(void)
{
    pthread_mutex_lock(&g_planned_path_mutex);
    memset(g_planned_waypoints, 0, sizeof(g_planned_waypoints));
    g_planned_waypoint_count = 0u;
    g_planned_task_source = SHUTTLE_TASK_SOURCE_NONE;
    pthread_mutex_unlock(&g_planned_path_mutex);
}

void Fleet_Reporter_Publish(void)
{
    if (g_fleet_udp_fd < 0) {
        return;
    }

    // 每调用 2 次发 1 帧，将 50ms 主循环节拍降频为约 10Hz 上报
    if ((++g_fleet_tick_cnt % FLEET_REPORT_DIVIDER) != 0u) {
        return;
    }

    ShuttleLocalStatePacket pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.magic = SHUTTLE_LOCAL_STATE_MAGIC;
    pkt.version = SHUTTLE_LOCAL_STATE_VERSION;
    pkt.board_id = (uint16_t)FlashInfo.board_id;

    unsigned char run_begin = 0;
    unsigned char run_mode = 0;
    unsigned char err_total = 0;
    unsigned char move_dir = 0;
    unsigned char target_pt[3] = {0, 0, 0};
    unsigned char start_id[3] = {0, 0, 0};
    unsigned char end_id[3] = {0, 0, 0};
    unsigned char task_source = SHUTTLE_TASK_SOURCE_NONE;
    unsigned char trajectory_active = 0;

    // 一次性从主控共享结构体读出所需字段，缩短持锁时间
    pthread_mutex_lock(&RamData_mutex);
    run_begin = RamData.run_begin;
    run_mode = RamData.run_mode;
    err_total = RamData.err_total;
    move_dir = RamData.move_dir;
    target_pt[0] = RamData.TP_target_point[0];
    target_pt[1] = RamData.TP_target_point[1];
    target_pt[2] = RamData.TP_target_point[2];
    start_id[0] = RamData.TP_start_id[0];
    start_id[1] = RamData.TP_start_id[1];
    start_id[2] = RamData.TP_start_id[2];
    end_id[0] = RamData.TP_end_id[0];
    end_id[1] = RamData.TP_end_id[1];
    end_id[2] = RamData.TP_end_id[2];
    task_source = RamData.task_source;
    trajectory_active = RamData.trajectory_active;

    // 停车回到空闲或切入手动时，自动清理已完成任务的轨迹激活标记
    if (run_begin == order_stop || run_mode == 0u) {
        if (RamData.trajectory_active != 0u) {
            RamData.trajectory_active = 0u;
        }
        if (run_begin == order_stop) {
            RamData.task_source = SHUTTLE_TASK_SOURCE_NONE;
        }
    }
    pthread_mutex_unlock(&RamData_mutex);

    int traveling = is_travel_run_begin(run_begin);
    int scan_valid = (g_scan_data.scan_flag == 1u) &&
                     is_valid_point(g_scan_data.x, g_scan_data.y, g_scan_data.z);

    // 当前位置：行走途中若实时扫到有效码则优先使用最新扫码点，否则使用逻辑点位 TP_target_point
    if (traveling && scan_valid) {
        pkt.cur_x = g_scan_data.x;
        pkt.cur_y = g_scan_data.y;
        pkt.cur_z = g_scan_data.z;
    } else if (is_valid_point(target_pt[0], target_pt[1], target_pt[2])) {
        pkt.cur_x = target_pt[0];
        pkt.cur_y = target_pt[1];
        pkt.cur_z = target_pt[2];
    } else if (is_valid_point(g_scan_data.x, g_scan_data.y, g_scan_data.z)) {
        pkt.cur_x = g_scan_data.x;
        pkt.cur_y = g_scan_data.y;
        pkt.cur_z = g_scan_data.z;
    }

    // 优先使用本地规划器写入的完整多段折线（拐弯停车换向期间不闪烁）；手动或故障时抑制
    ShuttleLocalPathPoint planned_waypoints[SHUTTLE_LOCAL_STATE_MAX_WAYPOINTS];
    uint8_t planned_count = 0u;
    uint8_t planned_source = SHUTTLE_TASK_SOURCE_NONE;
    pthread_mutex_lock(&g_planned_path_mutex);
    if (run_mode == 0u) {
        memset(g_planned_waypoints, 0, sizeof(g_planned_waypoints));
        g_planned_waypoint_count = 0u;
        g_planned_task_source = SHUTTLE_TASK_SOURCE_NONE;
    } else if (g_planned_waypoint_count >= 2u &&
               g_planned_waypoint_count <= SHUTTLE_LOCAL_STATE_MAX_WAYPOINTS) {
        planned_count = g_planned_waypoint_count;
        planned_source = g_planned_task_source;
        memcpy(planned_waypoints, g_planned_waypoints,
               planned_count * sizeof(ShuttleLocalPathPoint));
    }
    pthread_mutex_unlock(&g_planned_path_mutex);

    int has_planned_path = (run_mode == 1u) && (err_total == 0u) && (planned_count >= 2u);

    // 无完整折线时回退到底盘单段轨迹（兼容 PES 单段下发）
    int has_valid_traj = (run_mode == 1u) &&
                         traveling &&
                         (trajectory_active == 1u) &&
                         is_valid_point(start_id[0], start_id[1], start_id[2]) &&
                         is_valid_point(end_id[0], end_id[1], end_id[2]) &&
                         (start_id[0] != end_id[0] ||
                          start_id[1] != end_id[1] ||
                          start_id[2] != end_id[2]);

    if (has_planned_path) {
        pkt.has_trajectory = 1u;
        pkt.start_x = planned_waypoints[0].x;
        pkt.start_y = planned_waypoints[0].y;
        pkt.start_z = planned_waypoints[0].z;
        pkt.end_x = planned_waypoints[planned_count - 1u].x;
        pkt.end_y = planned_waypoints[planned_count - 1u].y;
        pkt.end_z = planned_waypoints[planned_count - 1u].z;
        pkt.waypoint_count = planned_count;
        memcpy(pkt.waypoints, planned_waypoints,
               planned_count * sizeof(ShuttleLocalPathPoint));
        pkt.task_source = (planned_source == SHUTTLE_TASK_SOURCE_PES ||
                           planned_source == SHUTTLE_TASK_SOURCE_SELF)
                              ? planned_source
                              : SHUTTLE_TASK_SOURCE_SELF;
    } else if (has_valid_traj) {
        pkt.has_trajectory = 1u;
        pkt.start_x = start_id[0];
        pkt.start_y = start_id[1];
        pkt.start_z = start_id[2];
        pkt.end_x = end_id[0];
        pkt.end_y = end_id[1];
        pkt.end_z = end_id[2];
        pkt.waypoint_count = 2u;
        pkt.waypoints[0].x = start_id[0];
        pkt.waypoints[0].y = start_id[1];
        pkt.waypoints[0].z = start_id[2];
        pkt.waypoints[1].x = end_id[0];
        pkt.waypoints[1].y = end_id[1];
        pkt.waypoints[1].z = end_id[2];
        pkt.task_source = (task_source == SHUTTLE_TASK_SOURCE_PES ||
                           task_source == SHUTTLE_TASK_SOURCE_SELF)
                              ? task_source
                              : SHUTTLE_TASK_SOURCE_NONE;
    } else {
        pkt.has_trajectory = 0u;
        pkt.waypoint_count = 0u;
        pkt.task_source = SHUTTLE_TASK_SOURCE_NONE;
    }

    // 电池电量与充电状态（测试车未接 485 电池时 g_battery_data 为全 0，此处固定上报 0）
    unsigned int pct = (unsigned int)g_battery_data.percentage / 10u;
    if (pct > 100u) {
        pct = 100u;
    }
    pkt.battery_pct = (uint8_t)pct;

    uint8_t is_charging = 0u;
    if (run_begin == order_stop &&
        g_battery_data.current > 50 &&
        g_battery_data.current < 300) {
        is_charging = 1u;
    }
    pkt.is_charging = is_charging;

    // 车辆状态（对齐 task.c Updata_To_Rcs_Data + 充电识别；多段换向间隙仍保持任务中）
    if (run_mode == 0u) {
        pkt.car_state = (err_total != 0u)
                            ? SHUTTLE_CAR_STATE_ERROR
                            : SHUTTLE_CAR_STATE_CONTROL;
    } else if (run_begin == order_stop) {
        if (err_total != 0u) {
            pkt.car_state = SHUTTLE_CAR_STATE_ERROR;
        } else if (has_planned_path) {
            pkt.car_state = SHUTTLE_CAR_STATE_BUSY;
        } else if (is_charging != 0u) {
            pkt.car_state = SHUTTLE_CAR_STATE_CHARGING;
        } else {
            pkt.car_state = SHUTTLE_CAR_STATE_READY;
        }
    } else {
        pkt.car_state = SHUTTLE_CAR_STATE_BUSY;
    }

    pkt.move_dir = (traveling || run_begin == order_run_front_hand) ? move_dir : 0u;
    pkt.run_mode = run_mode;
    pkt.is_moving = (traveling || run_begin == order_run_front_hand) ? 1u : 0u;
    pkt.has_rack = (g_IO.Front_thing || g_IO.Back_thing) ? 1u : 0u;
    pkt.has_error = (err_total != 0u) ? 1u : 0u;
    pkt.timestamp_ms = get_utc_time_ms();

    // 非阻塞发送，对端未启动或丢包时不阻塞主控线程
    (void)sendto(g_fleet_udp_fd,
                 &pkt,
                 sizeof(pkt),
                 MSG_DONTWAIT,
                 (const struct sockaddr *)&g_fleet_dst_addr,
                 sizeof(g_fleet_dst_addr));
}

void Fleet_Reporter_Close(void)
{
    Fleet_Reporter_ClearPlannedPath();
    if (g_fleet_udp_fd >= 0) {
        close(g_fleet_udp_fd);
        g_fleet_udp_fd = -1;
    }
    g_fleet_tick_cnt = 0;
}
