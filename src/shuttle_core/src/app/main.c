#include <signal.h>
#include <stdbool.h>
#include <pthread.h>
#include <stdlib.h>
#include <stdio.h>
#include <unistd.h>
#include "task.h"
#include "distance_calculator.h"
#include "local_inbound.h"
#include "local_task_config.h"
#include "local_task_planner.h"
#include "position_data_store.h"
#include "../common/log.h"

static volatile bool g_running = true;

// 默认日志文件路径和配置
#define LOG_FILE_PATH       "logs/linux_shuttle.log"
#define LOG_MAX_SIZE_MB     1024     // 单文件最大 1024MB
#define LOG_MAX_FILES       10       // 按大小轮转保留 10 个历史文件
#define LOG_MAX_DAYS        10       // 按天轮转保留 10 天

// 信号处理函数
static void signal_handler(int signum)
{
    (void)signum;
    g_running = false;
    Set_Task_Stop();  // 通知任务循环停止
    LocalTaskPlanner_RequestStop();
    LOG_INFO("收到信号 %d, 准备退出...", signum);
}

// 本地表单常驻监听线程（当前纯本地模式，仅基于本地 CSV 运行）：
// - 当 sku_data.csv 不存在或无待办记录时静默休眠，不打报错；
// - 检测到待办记录时：确保本地点位表 position_data.csv 与距离表就绪，
//   顺序执行四阶段入/出库并写回本地 CSV（暂不连接 MySQL，后续兼容 PES 时恢复）。
static void *local_task_planner_thread(void *arg)
{
    int error_reported = 0;
    (void)arg;

    LOG_INFO("[local_inbound] 本地表单常驻线程已启动, sku_file=%s, task_file=%s, execute=%d, db_write=%d",
             LOCAL_SKU_DEFAULT_FILE, LOCAL_BUSINESS_TASK_DEFAULT_FILE,
             LocalTaskConfig_IsExecutionEnabled(),
             LocalTaskConfig_IsDbSyncWriteEnabled());

    while (g_running)
    {
        if (LocalInbound_HasPendingWork(LOCAL_SKU_DEFAULT_FILE))
        {
            // 通知点位存储层本地任务正在执行，避免并发修改冲突
            PositionDataSetLocalTaskActive(1);
            // 当前纯本地模式暂不连接数据库，后续兼容 PES 时恢复 MySQL 同步：
            // if (PositionDataIsDbConfigured() && !PositionDataSyncBeforeLocalTask())
            // {
            //     LOG_WARN("[local_inbound] 执行前数据库同步失败，将继续使用当前本地点位表");
            // }
            // 确保本地点位表与距离查询表已就绪
            PositionDataEnsureInitializedFromCsv(local_file);
            if (!IsDistanceMapAvailable())
            {
                DistanceInitLocal(local_file);
            }

            {
                // 串行处理 sku_data.csv 中的待办入/出库任务，完成后释放占用标志
                int result = LocalInbound_RunPendingOnce(
                    LOCAL_SKU_DEFAULT_FILE,
                    LOCAL_BUSINESS_TASK_DEFAULT_FILE,
                    local_file);
                PositionDataSetLocalTaskActive(0);

                if (result != 0 && g_running)
                {
                    if (!error_reported)
                    {
                        LOG_ERROR("[local_inbound] 本地任务处理未完成，请核对 CSV 与车辆状态后重试");
                        error_reported = 1;
                    }
                }
                else
                {
                    error_reported = 0;
                }
            }
        }
        else
        {
            error_reported = 0;
        }

        // 100ms 一段地等待，退出信号到来时快速响应。
        for (int wait_count = 0; wait_count < 10 && g_running; ++wait_count)
            usleep(100000);
    }

    LOG_INFO("[local_inbound] 常驻任务线程已停止");
    return NULL;
}

int main(void)
{
    pthread_t planner_thread;
    int planner_thread_started = 0;

    // 初始化日志系统
    if (log_init(LOG_DEFAULT_LEVEL, LOG_FILE_PATH,
                 LOG_MAX_SIZE_MB, LOG_MAX_FILES, LOG_MAX_DAYS) != 0) {
        fprintf(stderr, "main(): 日志系统初始化失败\n");
        return EXIT_FAILURE;
    }

    // 注册信号处理器
    signal(SIGINT, signal_handler);   // Ctrl+C
    signal(SIGTERM, signal_handler);  // kill命令
    signal(SIGPIPE, SIG_IGN);         // 客户端断开时避免 send() 触发 SIGPIPE 退出进程

    // 初始化
    int ret = Init_Model();
    if (ret != 0) {
        LOG_ERROR("Init_Model() 失败, 错误码=%d", ret);
        log_close();
        return EXIT_FAILURE;
    }

    // 常驻启动本地表单监听线程（无表或空表时静默待命）
    if (pthread_create(&planner_thread, NULL, local_task_planner_thread, NULL) != 0) {
        LOG_ERROR("本地任务规划线程创建失败");
        Close_Model();
        log_close();
        return EXIT_FAILURE;
    }
    planner_thread_started = 1;

    // 主任务循环
    while (g_running)
    {
        Task_Run();
    }

    // 主循环退出后，先优雅停止本地任务规划线程，再释放底盘与外设资源
    if (planner_thread_started) {
        g_running = false;
        LocalTaskPlanner_RequestStop();
        pthread_join(planner_thread, NULL);
    }

    // 释放资源
    Close_Model();
    LOG_INFO("程序退出");
    log_close();
    return EXIT_SUCCESS;
}
