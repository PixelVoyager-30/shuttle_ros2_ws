#ifndef _LOG_H_
#define _LOG_H_

#include <stdio.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================
 * 日志级别定义
 * ============================================================ */
typedef enum {
    LOG_LEVEL_DEBUG = 0,   /* 调试信息，仅开发/排查时启用 */
    LOG_LEVEL_INFO  = 1,   /* 一般运行信息（初始化成功、状态变更） */
    LOG_LEVEL_WARN  = 2,   /* 警告（超时重试、参数越界但可恢复） */
    LOG_LEVEL_ERROR = 3,   /* 错误（操作失败、通信中断） */
    LOG_LEVEL_FATAL = 4,   /* 致命错误（系统无法继续运行） */
    LOG_LEVEL_OFF   = 5,   /* 关闭所有日志输出 */
} log_level_t;

/* 默认日志级别：Makefile 可通过 -D 覆盖，否则兜底为 INFO */
#ifndef LOG_DEFAULT_LEVEL
#define LOG_DEFAULT_LEVEL  LOG_LEVEL_INFO
#endif

/* ============================================================
 * 日志初始化
 *
 * 参数:
 *   level       - 初始日志级别，低于此级别的日志不输出
 *   log_file    - 日志文件路径，NULL 表示仅输出到 stderr
 *   max_size_mb - 单个日志文件最大大小（MB），0 表示不限制
 *   max_files   - 保留的历史日志文件数量（按大小轮转），0 表示不轮转
 *   max_days    - 按天轮转保留天数，0 表示不按天轮转
 *
 * 返回值: 0 成功, -1 失败
 * ============================================================ */
int log_init(log_level_t level, const char *log_file,
             int max_size_mb, int max_files, int max_days);

/* ============================================================
 * 关闭日志系统，刷新并关闭日志文件
 * ============================================================ */
void log_close(void);

/* ============================================================
 * 运行时动态设置日志级别
 * ============================================================ */
void log_set_level(log_level_t level);

/* ============================================================
 * 获取当前日志级别
 * ============================================================ */
log_level_t log_get_level(void);

/* ============================================================
 * 底层写日志函数（通常不直接调用，使用下面的宏）
 *
 * 格式: [时间戳] [级别] [文件:行号 函数名] 消息
 * ============================================================ */
void log_write(log_level_t level, const char *file, int line,
               const char *func, const char *fmt, ...)
               __attribute__((format(printf, 5, 6)));

/* ============================================================
 * 日志宏（推荐使用）
 *
 * 自动获取 __FILE__, __LINE__, __func__
 * 用法同 printf:
 *   LOG_INFO("初始化完成, board_id=%d", FlashInfo.board_id);
 *   LOG_ERROR("Can_Init(2) 失败, 错误码=%d", ret);
 * ============================================================ */

#ifdef LOG_DISABLE
/* 编译时完全禁用日志 */
#define LOG_DEBUG(fmt, ...)   ((void)0)
#define LOG_INFO(fmt, ...)    ((void)0)
#define LOG_WARN(fmt, ...)    ((void)0)
#define LOG_ERROR(fmt, ...)   ((void)0)
#define LOG_FATAL(fmt, ...)   ((void)0)
#else
#define LOG_DEBUG(fmt, ...) \
    log_write(LOG_LEVEL_DEBUG, __FILE__, __LINE__, __func__, fmt, ##__VA_ARGS__)
#define LOG_INFO(fmt, ...) \
    log_write(LOG_LEVEL_INFO,  __FILE__, __LINE__, __func__, fmt, ##__VA_ARGS__)
#define LOG_WARN(fmt, ...) \
    log_write(LOG_LEVEL_WARN,  __FILE__, __LINE__, __func__, fmt, ##__VA_ARGS__)
#define LOG_ERROR(fmt, ...) \
    log_write(LOG_LEVEL_ERROR, __FILE__, __LINE__, __func__, fmt, ##__VA_ARGS__)
#define LOG_FATAL(fmt, ...) \
    log_write(LOG_LEVEL_FATAL, __FILE__, __LINE__, __func__, fmt, ##__VA_ARGS__)
#endif

#ifdef __cplusplus
}
#endif

#endif /* _LOG_H_ */
