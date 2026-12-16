#include "local_task_config.h"

#include <ctype.h>
#include <errno.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../common/log.h"

#define LOCAL_CFG_MAX_HANDOVER 16

typedef struct
{
    int x;
    int y;
    int z;
} LocalCfgPoint;

typedef struct
{
    int execute_enable;
    int db_sync_write_enable;
    LocalCfgPoint handover_points[LOCAL_CFG_MAX_HANDOVER];
    int handover_count;
} LocalTaskConfigState;

static pthread_mutex_t g_cfg_mutex = PTHREAD_MUTEX_INITIALIZER;
static LocalTaskConfigState g_cfg = {
    1,
    1,
    {{1, 1, 1}},
    1
};

// 去掉字符串首尾空白字符（直接原地修改）
static char* TrimSpaces(char* text)
{
    char* end;
    while (*text && isspace((unsigned char)*text))
        ++text;
    end = text + strlen(text);
    while (end > text && isspace((unsigned char)end[-1]))
        *--end = '\0';
    return text;
}

// 解析 "0" 或 "1" 布尔开关值，合法返回 1，非法返回 0
static int ParseBinaryFlag(const char* text, int* out)
{
    if (!text || !out)
        return 0;
    if (strcmp(text, "0") == 0)
    {
        *out = 0;
        return 1;
    }
    if (strcmp(text, "1") == 0)
    {
        *out = 1;
        return 1;
    }
    return 0;
}

// 解析单个坐标文本 "x/y/z"（范围 1~255），非法格式返回 0
static int ParsePointToken(const char* token, LocalCfgPoint* out)
{
    int x, y, z;
    char tail;
    if (!token || !*token || !out)
        return 0;
    if (sscanf(token, "%d/%d/%d%c", &x, &y, &z, &tail) != 3)
        return 0;
    if (x <= 0 || x > 255 || y <= 0 || y > 255 || z <= 0 || z > 255)
        return 0;
    out->x = x;
    out->y = y;
    out->z = z;
    return 1;
}

// 解析逗号分隔的坐标列表（如 "1/1/1,1/2/1"），任一项非法则整体返回 0
static int ParsePointList(const char* text, LocalCfgPoint* list, int capacity,
                          int* out_count, int allow_empty)
{
    char buf[1024];
    char* cursor;
    int count = 0;

    if (!text || !list || capacity <= 0 || !out_count)
        return 0;
    if (strlen(text) >= sizeof(buf))
        return 0;

    strcpy(buf, text);
    cursor = TrimSpaces(buf);
    if (!*cursor)
    {
        if (!allow_empty)
            return 0;
        *out_count = 0;
        return 1;
    }

    while (*cursor)
    {
        char* comma = strchr(cursor, ',');
        char* item;
        LocalCfgPoint pt;

        if (comma)
            *comma = '\0';
        item = TrimSpaces(cursor);
        if (!*item || count >= capacity || !ParsePointToken(item, &pt))
            return 0;
        list[count++] = pt;
        if (!comma)
            break;
        cursor = comma + 1;
    }

    *out_count = count;
    return 1;
}

// 写入默认配置：允许执行、关闭数据库同步写回、默认交接点为 1/1/1
static void FillDefaultState(LocalTaskConfigState* state)
{
    memset(state, 0, sizeof(*state));
    state->execute_enable = 1;
    state->db_sync_write_enable = 0;
    state->handover_points[0].x = 1;
    state->handover_points[0].y = 1;
    state->handover_points[0].z = 1;
    state->handover_count = 1;
}

void LocalTaskConfig_ResetDefaults(void)
{
    pthread_mutex_lock(&g_cfg_mutex);
    FillDefaultState(&g_cfg);
    pthread_mutex_unlock(&g_cfg_mutex);
}

int LocalTaskConfig_Load(const char* path)
{
    const char* cfg_path = (path && *path) ? path : LOCAL_TASK_CONFIG_FILE;
    FILE* fp;
    char line[1024];
    unsigned int line_no = 0;
    LocalTaskConfigState next_cfg;

    // 1. 先准备好默认配置；配置文件不存在时静默沿用默认配置
    FillDefaultState(&next_cfg);
    fp = fopen(cfg_path, "r");
    if (!fp)
    {
        if (errno == ENOENT)
        {
            pthread_mutex_lock(&g_cfg_mutex);
            g_cfg = next_cfg;
            pthread_mutex_unlock(&g_cfg_mutex);
            LOG_INFO("[local_task_config] 未配置 %s，使用默认配置(execute=1, handover=1/1/1, db_write=0)",
                     cfg_path);
            return 1;
        }
        LOG_ERROR("[local_task_config] 读取 %s 失败: %s，回退默认配置",
                  cfg_path, strerror(errno));
        LocalTaskConfig_ResetDefaults();
        return 0;
    }

    // 2. 逐行读取 key=value（跳过空行、# 注释与首行 UTF-8 BOM）
    while (fgets(line, sizeof(line), fp))
    {
        char* key;
        char* value;
        char* eq;
        ++line_no;
        if (!strchr(line, '\n') && !feof(fp))
            goto invalid;
        if (line_no == 1 && (unsigned char)line[0] == 0xEF &&
            (unsigned char)line[1] == 0xBB && (unsigned char)line[2] == 0xBF)
            memmove(line, line + 3, strlen(line + 3) + 1);

        key = TrimSpaces(line);
        if (!*key || *key == '#')
            continue;
        eq = strchr(key, '=');
        if (!eq)
            goto invalid;
        *eq = '\0';
        key = TrimSpaces(key);
        value = TrimSpaces(eq + 1);

        if (strcmp(key, "execute_enable") == 0)
        {
            if (!ParseBinaryFlag(value, &next_cfg.execute_enable))
                goto invalid;
        }
        else if (strcmp(key, "db_sync_write_enable") == 0)
        {
            if (!ParseBinaryFlag(value, &next_cfg.db_sync_write_enable))
                goto invalid;
        }
        else if (strcmp(key, "handover_points") == 0 ||
                 strcmp(key, "handover_point") == 0)
        {
            if (!ParsePointList(value, next_cfg.handover_points,
                                LOCAL_CFG_MAX_HANDOVER,
                                &next_cfg.handover_count, 0))
                goto invalid;
        }
        else if (strcmp(key, "reserved_passage_points") == 0 ||
                 strcmp(key, "reserved_passage_point") == 0)
        {
            // 兼容旧配置文件：保留通道点已统一由数据库 gb_resource_position.location=0 控制。
            LOG_INFO("[local_task_config] %s 第 %u 行 %s 已弃用，禁放点位统一由数据库 location 字段控制，已忽略",
                     cfg_path, line_no, key);
        }
        else
        {
            goto invalid;
        }
    }

    if (ferror(fp))
        goto invalid;
    fclose(fp);

    // 3. 全部行校验通过后再整体切换生效，避免半截配置污染内存
    pthread_mutex_lock(&g_cfg_mutex);
    g_cfg = next_cfg;
    pthread_mutex_unlock(&g_cfg_mutex);

    LOG_INFO("[local_task_config] 加载成功 %s: execute=%d, db_write=%d, handover_count=%d",
             cfg_path, next_cfg.execute_enable, next_cfg.db_sync_write_enable,
             next_cfg.handover_count);
    return 1;

invalid:
    fclose(fp);
    LOG_ERROR("[local_task_config] 配置 %s 第 %u 行无效，保留默认配置",
              cfg_path, line_no);
    LocalTaskConfig_ResetDefaults();
    return 0;
}

int LocalTaskConfig_IsExecutionEnabled(void)
{
    int val;
    pthread_mutex_lock(&g_cfg_mutex);
    val = g_cfg.execute_enable;
    pthread_mutex_unlock(&g_cfg_mutex);
    return val;
}

void LocalTaskConfig_SetExecutionEnabled(int enabled)
{
    pthread_mutex_lock(&g_cfg_mutex);
    g_cfg.execute_enable = enabled ? 1 : 0;
    pthread_mutex_unlock(&g_cfg_mutex);
}

int LocalTaskConfig_IsDbSyncWriteEnabled(void)
{
    int val;
    pthread_mutex_lock(&g_cfg_mutex);
    val = g_cfg.db_sync_write_enable;
    pthread_mutex_unlock(&g_cfg_mutex);
    return val;
}

void LocalTaskConfig_SetDbSyncWriteEnabled(int enabled)
{
    pthread_mutex_lock(&g_cfg_mutex);
    g_cfg.db_sync_write_enable = enabled ? 1 : 0;
    pthread_mutex_unlock(&g_cfg_mutex);
}

int LocalTaskConfig_IsHandoverPoint(int x, int y, int z)
{
    int i;
    int found = 0;
    pthread_mutex_lock(&g_cfg_mutex);
    for (i = 0; i < g_cfg.handover_count; ++i)
    {
        if (g_cfg.handover_points[i].x == x &&
            g_cfg.handover_points[i].y == y &&
            g_cfg.handover_points[i].z == z)
        {
            found = 1;
            break;
        }
    }
    pthread_mutex_unlock(&g_cfg_mutex);
    return found;
}

int LocalTaskConfig_GetHandoverPointForLayer(int z, int* out_x, int* out_y)
{
    int i;
    int found = 0;
    pthread_mutex_lock(&g_cfg_mutex);
    for (i = 0; i < g_cfg.handover_count; ++i)
    {
        if (g_cfg.handover_points[i].z == z)
        {
            if (out_x) *out_x = g_cfg.handover_points[i].x;
            if (out_y) *out_y = g_cfg.handover_points[i].y;
            found = 1;
            break;
        }
    }
    pthread_mutex_unlock(&g_cfg_mutex);
    return found;
}

int LocalTaskConfig_SetHandoverPoints(const char* handover_csv)
{
    LocalCfgPoint next_handover[LOCAL_CFG_MAX_HANDOVER];
    int next_handover_count = 0;

    if (!handover_csv ||
        !ParsePointList(handover_csv, next_handover, LOCAL_CFG_MAX_HANDOVER,
                        &next_handover_count, 0))
        return 0;

    pthread_mutex_lock(&g_cfg_mutex);
    memcpy(g_cfg.handover_points, next_handover, sizeof(next_handover));
    g_cfg.handover_count = next_handover_count;
    pthread_mutex_unlock(&g_cfg_mutex);
    return 1;
}
