#include "log.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <time.h>
#include <pthread.h>
#include <sys/stat.h>
#include <unistd.h>
#include <errno.h>
#include <glob.h>

/* ============================================================
 * 内部数据结构
 * ============================================================ */

/* 日志系统全局状态 */
static struct {
    log_level_t     level;          /* 当前日志级别 */
    FILE           *fp;             /* 日志文件句柄，NULL 表示未打开 */
    char           *file_path;      /* 日志文件路径 */
    int             max_size_mb;    /* 单文件最大大小（MB） */
    int             max_files;      /* 最多保留历史文件数（按大小轮转） */
    int             max_days;       /* 按天轮转保留天数，0 表示不启用 */
    int             rotation_day;   /* 上次轮转的日期 YYYYMMDD，0 表示首次 */
    pthread_mutex_t mutex;          /* 线程安全锁 */
    int             initialized;    /* 是否已初始化 */
} g_log = {
    .level         = LOG_LEVEL_INFO,
    .fp            = NULL,
    .file_path     = NULL,
    .max_size_mb   = 0,
    .max_files     = 0,
    .max_days      = 0,
    .rotation_day  = 0,
    .initialized   = 0,
};

/* 日志级别对应的字符串标签 */
static const char *level_str[] = {
    "DEBUG",
    "INFO ",
    "WARN ",
    "ERROR",
    "FATAL",
};

/* ============================================================
 * 内部辅助函数
 * ============================================================ */

/**
 * @brief 获取当前时间戳字符串
 * 格式: YYYY-MM-DD HH:MM:SS.mmm
 */
static void get_timestamp(char *buf, size_t size)
{
    struct timespec ts;
    struct tm tm_info;

    clock_gettime(CLOCK_REALTIME, &ts);
    localtime_r(&ts.tv_sec, &tm_info);

    snprintf(buf, size, "%04d-%02d-%02d %02d:%02d:%02d.%03ld",
             tm_info.tm_year + 1900,
             tm_info.tm_mon + 1,
             tm_info.tm_mday,
             tm_info.tm_hour,
             tm_info.tm_min,
             tm_info.tm_sec,
             ts.tv_nsec / 1000000);
}

/**
 * @brief 清理超过保留天数的旧日志文件
 * 文件命名格式: logfile.YYYY-MM-DD
 */
static void clean_old_daily_logs(const char *file_path,
                                 int max_days, struct tm *today)
{
    char pattern[512];
    glob_t glob_buf;
    struct tm cutoff;
    time_t cutoff_time, file_time;

    if (max_days <= 0) return;

    snprintf(pattern, sizeof(pattern), "%s.*", file_path);

    if (glob(pattern, 0, NULL, &glob_buf) != 0) {
        return;  /* 无匹配文件 */
    }

    /* 计算截止日期 */
    memcpy(&cutoff, today, sizeof(cutoff));
    cutoff.tm_mday -= max_days;
    cutoff.tm_hour = 0;
    cutoff.tm_min  = 0;
    cutoff.tm_sec  = 0;
    cutoff_time = mktime(&cutoff);

    for (size_t i = 0; i < glob_buf.gl_pathc; i++) {
        const char *name  = glob_buf.gl_pathv[i];
        const char *dot   = strrchr(name, '.');
        const char *date_str;
        int y, m, d;
        struct tm file_date;

        if (!dot) continue;
        date_str = dot + 1;  /* 跳过最后一个 '.' */

        /* 必须是 YYYY-MM-DD 格式: 10 个字符, 第5和第8位是 '-' */
        if (strlen(date_str) != 10) continue;
        if (date_str[4] != '-' || date_str[7] != '-') continue;

        if (sscanf(date_str, "%d-%d-%d", &y, &m, &d) != 3) continue;

        memset(&file_date, 0, sizeof(file_date));
        file_date.tm_year = y - 1900;
        file_date.tm_mon  = m - 1;
        file_date.tm_mday = d;
        file_time = mktime(&file_date);

        if (file_time < cutoff_time) {
            remove(name);
        }
    }

    globfree(&glob_buf);
}

/**
 * @brief 检查并执行按天日志轮转
 * 必须在锁内调用
 */
static void check_date_rotate(void)
{
    time_t now;
    struct tm tm_info;
    char rotated_path[512];
    int today_ymd;

    if (!g_log.fp || g_log.max_days <= 0) {
        return;
    }

    time(&now);
    localtime_r(&now, &tm_info);
    today_ymd = (tm_info.tm_year + 1900) * 10000
              + (tm_info.tm_mon + 1) * 100
              + tm_info.tm_mday;

    if (today_ymd == g_log.rotation_day) {
        return;  /* 同一天，无需轮转 */
    }

    /* 日期变了，关闭当前文件 */
    fflush(g_log.fp);
    fclose(g_log.fp);
    g_log.fp = NULL;

    /* 重命名旧文件: linux_shuttle.log -> linux_shuttle.log.2026-07-19 */
    if (g_log.rotation_day > 0) {
        snprintf(rotated_path, sizeof(rotated_path), "%s.%04d-%02d-%02d",
                 g_log.file_path,
                 g_log.rotation_day / 10000,
                 (g_log.rotation_day / 100) % 100,
                 g_log.rotation_day % 100);
        if (rename(g_log.file_path, rotated_path) != 0) {
            fprintf(stderr, "[LOG] 日期轮转 rename 失败 %s -> %s: %s\n",
                    g_log.file_path, rotated_path, strerror(errno));
        }
    }

    /* 清理超过保留天数的旧日志 */
    clean_old_daily_logs(g_log.file_path, g_log.max_days, &tm_info);

    /* 打开新的当天日志文件 */
    g_log.fp = fopen(g_log.file_path, "a");
    if (!g_log.fp) {
        fprintf(stderr, "[LOG] 日期轮转后无法打开文件 %s: %s\n",
                g_log.file_path, strerror(errno));
    } else {
        setvbuf(g_log.fp, NULL, _IOLBF, 0);
    }

    g_log.rotation_day = today_ymd;
}

/**
 * @brief 检查并执行日志文件轮转（按大小）
 */
static void check_and_rotate(void)
{
    long file_size;
    char old_path[512];
    char new_path[512];
    int i;

    if (!g_log.fp || g_log.max_size_mb <= 0 || g_log.max_files <= 0) {
        return;
    }

    fflush(g_log.fp);
    file_size = ftell(g_log.fp);

    if (file_size < (long)(g_log.max_size_mb * 1024 * 1024)) {
        return;
    }

    /* 关闭当前文件 */
    fclose(g_log.fp);
    g_log.fp = NULL;

    /* 轮转旧文件: .log.2 -> .log.3, .log.1 -> .log.2, ... */
    for (i = g_log.max_files - 1; i >= 1; i--) {
        snprintf(old_path, sizeof(old_path), "%s.%d", g_log.file_path, i);
        snprintf(new_path, sizeof(new_path), "%s.%d", g_log.file_path, i + 1);
        rename(old_path, new_path);
    }

    /* 当前文件 -> .log.1 */
    snprintf(new_path, sizeof(new_path), "%s.1", g_log.file_path);
    rename(g_log.file_path, new_path);

    /* 重新打开新文件 */
    g_log.fp = fopen(g_log.file_path, "a");
    if (!g_log.fp) {
        fprintf(stderr, "[LOG] 日志轮转后无法打开文件 %s: %s\n",
                g_log.file_path, strerror(errno));
    }
}

/* ============================================================
 * 公开 API 实现
 * ============================================================ */

int log_init(log_level_t level, const char *log_file,
             int max_size_mb, int max_files, int max_days)
{
    if (g_log.initialized) {
        fprintf(stderr, "[LOG] 日志系统已初始化，忽略重复调用\n");
        return 0;
    }

    if (pthread_mutex_init(&g_log.mutex, NULL) != 0) {
        fprintf(stderr, "[LOG] 日志互斥锁初始化失败\n");
        return -1;
    }

    g_log.level = level;
    g_log.max_size_mb = max_size_mb;
    g_log.max_files = max_files;
    g_log.max_days = max_days;

    /* 打开日志文件 */
    if (log_file && log_file[0] != '\0') {
        g_log.file_path = strdup(log_file);
        if (!g_log.file_path) {
            fprintf(stderr, "[LOG] 内存分配失败\n");
            pthread_mutex_destroy(&g_log.mutex);
            return -1;
        }

        /*
         * 在打开文件前 stat，获取已有文件的最后修改日期，
         * 用于初始化 rotation_day，避免重启后误删当天日志。
         */
        {
            struct stat st;
            if (stat(log_file, &st) == 0) {
                struct tm tm_info;
                localtime_r(&st.st_mtime, &tm_info);
                g_log.rotation_day = (tm_info.tm_year + 1900) * 10000
                                   + (tm_info.tm_mon + 1) * 100
                                   + tm_info.tm_mday;
            } else {
                /* 文件不存在，首次运行，设 rotation_day = 0 */
                g_log.rotation_day = 0;
            }
        }

        g_log.fp = fopen(log_file, "a");
        if (!g_log.fp) {
            fprintf(stderr, "[LOG] 无法打开日志文件 %s: %s\n",
                    log_file, strerror(errno));
            free(g_log.file_path);
            g_log.file_path = NULL;
            pthread_mutex_destroy(&g_log.mutex);
            return -1;
        }

        /* 设置为行缓冲模式，确保每条日志及时写入 */
        setvbuf(g_log.fp, NULL, _IOLBF, 0);
    }

    g_log.initialized = 1;

    /* 写一条初始化成功日志 */
    LOG_INFO("日志系统初始化成功, 级别=%d, 文件=%s",
             (int)level, log_file ? log_file : "stderr");

    return 0;
}

void log_close(void)
{
    if (!g_log.initialized) {
        return;
    }

    pthread_mutex_lock(&g_log.mutex);

    /* 写一条关闭日志 */
    {
        char ts[32];
        get_timestamp(ts, sizeof(ts));
        if (g_log.fp) {
            fprintf(g_log.fp, "[%s] [INFO ] [log.c log_close] 日志系统关闭\n", ts);
        }
        fprintf(stderr, "[%s] [INFO ] [log.c log_close] 日志系统关闭\n", ts);
    }

    if (g_log.fp) {
        fflush(g_log.fp);
        fclose(g_log.fp);
        g_log.fp = NULL;
    }

    free(g_log.file_path);
    g_log.file_path = NULL;

    pthread_mutex_unlock(&g_log.mutex);
    pthread_mutex_destroy(&g_log.mutex);

    g_log.initialized = 0;
}

void log_set_level(log_level_t level)
{
    if (!g_log.initialized) {
        return;
    }
    pthread_mutex_lock(&g_log.mutex);
    g_log.level = level;
    pthread_mutex_unlock(&g_log.mutex);
}

log_level_t log_get_level(void)
{
    log_level_t lvl;
    if (!g_log.initialized) {
        return LOG_LEVEL_INFO;
    }
    pthread_mutex_lock(&g_log.mutex);
    lvl = g_log.level;
    pthread_mutex_unlock(&g_log.mutex);
    return lvl;
}

void log_write(log_level_t level, const char *file, int line,
               const char *func, const char *fmt, ...)
{
    char ts[32];
    const char *lvl_label;
    va_list args;
    int file_failed = 0;

    if (!g_log.initialized) {
        /* 日志系统未初始化时，简单输出到 stderr */
        fprintf(stderr, "[UNINIT] %s:%d %s: ", file, line, func);
        va_start(args, fmt);
        vfprintf(stderr, fmt, args);
        va_end(args);
        fprintf(stderr, "\n");
        fflush(stderr);
        return;
    }

    /* 级别过滤 */
    if (level < g_log.level) {
        return;
    }

    /* 级别标签 */
    lvl_label = (level >= LOG_LEVEL_DEBUG && level <= LOG_LEVEL_FATAL)
                ? level_str[level] : "?????";

    /* 时间戳 */
    get_timestamp(ts, sizeof(ts));

    pthread_mutex_lock(&g_log.mutex);

    /* 按天轮转检查（必须在写之前，保证写入当天的文件） */
    check_date_rotate();

    /* 输出到文件 */
    if (g_log.fp) {
        if (fprintf(g_log.fp, "[%s] [%s] [%s:%d %s] ",
                    ts, lvl_label, file, line, func) < 0) {
            file_failed = 1;
        } else {
            va_start(args, fmt);
            if (vfprintf(g_log.fp, fmt, args) < 0) {
                file_failed = 1;
            }
            va_end(args);
            if (!file_failed) {
                fprintf(g_log.fp, "\n");
            }
        }
    }

//    /* 输出到 stderr（始终输出，兼容现有 shell 重定向） */
//    fprintf(stderr, "[%s] [%s] [%s:%d %s] ",
//            ts, lvl_label, file, line, func);
//    va_start(args, fmt);
//    vfprintf(stderr, fmt, args);
//    va_end(args);
//    fprintf(stderr, "\n");
//    fflush(stderr);

    /* 如果文件写入失败，关闭文件句柄，避免后续重复失败 */
    if (file_failed && g_log.fp) {
        fprintf(stderr, "[%s] [ERROR] [log.c log_write] 日志文件写入失败，关闭文件句柄\n", ts);
        fclose(g_log.fp);
        g_log.fp = NULL;
    }

    pthread_mutex_unlock(&g_log.mutex);

    /* 检查是否需要轮转（在锁外执行，减少锁持有时间） */
    check_and_rotate();
}
