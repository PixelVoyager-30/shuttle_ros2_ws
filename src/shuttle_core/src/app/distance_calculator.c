#include "distance_calculator.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/*
 * 模块职责：
 * 1. 只读 rssi_collector 维护好的本地点位 CSV。
 * 2. 提供距离查询、地图边界统计和遍历辅助能力。
 * 3. 不写 CSV，也不访问数据库。
 *
 * 说明：
 * - CSV 兼容 6 列（xyz,distance_x,distance_y,state,junction,RSSI）
 *   和 7 列（xyz,distance_x,distance_y,state,junction,RSSI,pallet_id）格式。
 * - junction 与 pallet_id 字段只做表头和数据合法性校验，不参与距离计算和遍历规则。
 */
#define CSV_LINE_MAX 512

static char g_local_file[256] = {0};
static int* g_row_max_x = NULL;
static int g_row_cache_size = 0;
static int g_last_x = 0;
static int g_last_y = 0;

const char* local_file = "position_data.csv";

/* 清空模块状态，并释放动态行缓存。 */
static void ResetDistanceState(void)
{
    g_local_file[0] = '\0';
    free(g_row_max_x);
    g_row_max_x = NULL;
    g_row_cache_size = 0;
    g_last_x = 0;
    g_last_y = 0;
}

/* 按实际 Y 坐标扩展每行最大 X 的缓存。 */
static int EnsureRowCacheCapacity(int y)
{
    int new_size;
    int* new_cache;
    int i;

    if (y < 0)
        return 0;
    if (y < g_row_cache_size)
        return 1;

    new_size = g_row_cache_size ? g_row_cache_size : 256;
    while (new_size <= y)
        new_size *= 2;

    new_cache = (int*)realloc(g_row_max_x, (size_t)new_size * sizeof(int));
    if (!new_cache)
        return 0;

    for (i = g_row_cache_size; i < new_size; i++)
        new_cache[i] = 0;

    g_row_max_x = new_cache;
    g_row_cache_size = new_size;
    return 1;
}

/* 按逗号拆分一行 CSV，并保留空字段。 */
static int SplitCsvLine(char* line, char** fields, int max_fields)
{
    int count = 0;
    char* p = line;

    if (!line || !fields || max_fields <= 0)
        return 0;

    line[strcspn(line, "\r\n")] = '\0';
    fields[count++] = p;
    while (*p && count < max_fields)
    {
        if (*p == ',')
        {
            *p = '\0';
            fields[count++] = p + 1;
        }
        p++;
    }
    return count;
}

/* 校验一个文本字段是否为合法整数。 */
static int ParseCsvInt(const char* value)
{
    char* end = NULL;

    if (!value || !*value)
        return 0;

    strtol(value, &end, 0);    // 兼容十六进制，junction 数据为0x00 0x01
    return end != value && *end == '\0';
}

/* 绑定并校验本地地图 CSV。 */
int DistanceInitLocal(const char* csv_file)
{
    FILE* fp;
    char line[CSV_LINE_MAX];
    int row_count = 0;

    int expected_cols = 0;

    if (!csv_file || !*csv_file)
        return 0;

    /* 每次重新绑定前先清空旧状态，失败后模块保持未初始化。 */
    ResetDistanceState();

    fp = fopen(csv_file, "r");
    if (!fp)
        return 0;

    if (!fgets(line, sizeof(line), fp))
    {
        fclose(fp);
        return 0;
    }

    if ((unsigned char)line[0] == 0xEF &&
        (unsigned char)line[1] == 0xBB &&
        (unsigned char)line[2] == 0xBF)
    {
        memmove(line, line + 3, strlen(line + 3) + 1);
    }
    line[strcspn(line, "\r\n")] = '\0';
    if (strcmp(line, "xyz,distance_x,distance_y,state,junction,RSSI") == 0)
        expected_cols = 6;
    else if (strcmp(line, "xyz,distance_x,distance_y,state,junction,RSSI,pallet_id") == 0)
        expected_cols = 7;
    else if (strcmp(line, "xyz,distance_x,distance_y,state,junction,RSSI,pallet_id,location") == 0)
        expected_cols = 8;
    else
    {
        fclose(fp);
        return 0;
    }

    while (fgets(line, sizeof(line), fp))
    {
        char* fields[10];
        int count;

        line[strcspn(line, "\r\n")] = '\0';
        if (!line[0])
            continue;

        count = SplitCsvLine(line, fields, 10);
        if (count != expected_cols || !fields[0][0] ||
            !ParseCsvInt(fields[1]) ||
            !ParseCsvInt(fields[2]) ||
            !ParseCsvInt(fields[3]) ||
            !ParseCsvInt(fields[4]) ||
            (fields[5][0] && !ParseCsvInt(fields[5])) ||
            (expected_cols >= 8 && !ParseCsvInt(fields[7])))
        {
            fclose(fp);
            return 0;
        }
        row_count++;
    }

    fclose(fp);
    if (row_count == 0)
        return 0;

    snprintf(g_local_file, sizeof(g_local_file), "%s", csv_file);
    return 1;
}

/* 查询某个点位对应的距离坐标。 */
int QueryPointLocal(const char* point_code, int* distance_x, int* distance_y)
{
    FILE* fp;
    char line[CSV_LINE_MAX];

    if (!point_code || !distance_x || !distance_y || g_local_file[0] == '\0')
        return 0;

    fp = fopen(g_local_file, "r");
    if (!fp)
        return 0;

    if (!fgets(line, sizeof(line), fp))
    {
        fclose(fp);
        return 0;
    }

    while (fgets(line, sizeof(line), fp))
    {
        char xyz[32];
        int dx;
        int dy;

        if (sscanf(line, "%31[^,],%d,%d", xyz, &dx, &dy) == 3 &&
            strcmp(xyz, point_code) == 0)
        {
            *distance_x = dx;
            *distance_y = dy;
            fclose(fp);
            return 1;
        }
    }

    fclose(fp);
    return 0;
}

/* 计算两个点位在同一直线上的距离。 */
int GetDistanceFromLocal(const char* point1, const char* point2)
{
    int x1;
    int y1;
    int x2;
    int y2;

    if (!QueryPointLocal(point1, &x1, &y1))
        return -1;
    if (!QueryPointLocal(point2, &x2, &y2))
        return -1;

    if (x1 == x2)
        return abs(y1 - y2);
    if (y1 == y2)
        return abs(x1 - x2);
    return -1;
}

/* 检查当前是否已经绑定可读的地图 CSV。 */
int IsDistanceMapAvailable(void)
{
    FILE* fp;

    if (g_local_file[0] == '\0')
        return 0;

    fp = fopen(g_local_file, "r");
    if (!fp)
        return 0;

    fclose(fp);
    return 1;
}

/* 清空当前绑定的 CSV 路径和遍历缓存。 */
void DistanceClose(void)
{
    ResetDistanceState();
}

/**
 * @brief 从本地 CSV 获取地图边界（X/Y/Z 最大值）
 */
int GetMapBounds(int* max_x, int* max_y, int* max_z)
{
    FILE* fp;
    char line[CSV_LINE_MAX];

    if (!max_x || !max_y || !max_z || g_local_file[0] == '\0')
        return 0;

    fp = fopen(g_local_file, "r");
    if (!fp)
        return 0;

    if (!fgets(line, sizeof(line), fp))
    {
        fclose(fp);
        return 0;
    }

    *max_x = 0;
    *max_y = 0;
    *max_z = 0;
    if (g_row_max_x && g_row_cache_size > 0)
        memset(g_row_max_x, 0, (size_t)g_row_cache_size * sizeof(int));

    /* 按实际扫描到的最大 Y 动态扩展行缓存，不再受固定行数限制。 */
    while (fgets(line, sizeof(line), fp))
    {
        int x;
        int y;
        int z;

        if (sscanf(line, "%d/%d/%d", &x, &y, &z) == 3)
        {
            if (x > *max_x)
                *max_x = x;
            if (y > *max_y)
                *max_y = y;
            if (z > *max_z)
                *max_z = z;

            if (y > 0)
            {
                if (!EnsureRowCacheCapacity(y))
                {
                    fclose(fp);
                    return 0;
                }
                if (x > g_row_max_x[y])
                    g_row_max_x[y] = x;
            }
        }
    }

    fclose(fp);
    return 1;
}

/**
 * @brief 获取指定 Y 行的最大 X 值
 *
 * @param y  行号（Y 坐标）
 * @return 该行最大 X 值，未找到返回 0
 */
int GetRowMaxX(int y)
{
    if (y > 0 && y < g_row_cache_size)
        return g_row_max_x[y];
    return 0;
}


/**
 * @brief 根据当前点位查找地图路径上的下一点位
 *
 * 地图路径规则（蛇形折返，每行末尾先回到同行的 X=2 再换行）：
 *
 *   第一行：1/1/z → 2/1/z → ... → max_x/1/z → 2/1/z (先回同行 X=2) → 2/2/z (再跳到下一行)
 *   第二行：2/2/z → 1/2/z (回退) → 2/2/z → ... → max_x/2/z → 2/2/z → 2/3/z
 *   第三行：2/3/z → 1/3/z (回退) → 2/3/z → ... → max_x/3/z → 2/3/z → 2/4/z
 *   ......
 *   最后一行末尾 → 循环回 1/1/z
 */
void search_next_point(int x, int y, int z, int* next_x, int* next_y, int* next_z)
{
    int max_x;
    int max_y;
    int max_z;
    int came_from_max_x;  // 上一步是否从 max_x 跳回 x=2 
    int just_switched_row;// 是否刚换行 

    if (!next_x || !next_y || !next_z)
        return;

    /* 遍历路径依赖当前 CSV 中的地图形状。 */
    if (!GetMapBounds(&max_x, &max_y, &max_z))
    {
        *next_x = x;
        *next_y = y;
        *next_z = z;
        return;
    }
    
    // 获取此行的最大X
    max_x = GetRowMaxX(y);

    // Note:保留当前穿梭车地图的既有规则：第 2 行特殊处理、总行数固定。
    {
        // 第二行有异物，最大值处理
        if (y == 2)
            max_x = 4;
        // 遍历8行
        max_y = 8;
    }

    *next_z = z;
    just_switched_row = (y != g_last_y && g_last_y != 0);
    came_from_max_x = (g_last_x == max_x && y == g_last_y);

    if (y == 1)
    {
        if (came_from_max_x)
        {
            /* 刚从 max_x 回到 2/1，跳到下一行 */
            *next_x = 2;
            *next_y = y + 1;
        }
        else if (x < max_x)
        {
            /* 递增 */
            *next_x = x + 1;
            *next_y = y;
        }
        else /* x == max_x，行末：回到同行 X=2 */
        {
            *next_x = 2;
            *next_y = y;
        }
    }
    else  /* y >= 2 */
    {
        if (just_switched_row)
        {
            /* 刚换行到 2/y：回退到 1/y */
            *next_x = 1;
            *next_y = y;
        }
        else if (came_from_max_x)
        {
            /* 从 max_x 回到 2/y：跳到下一行 */
            if (y < max_y)
            {
                *next_x = 2;
                *next_y = y + 1;
            }
            else
            {
                /* 最后一行末尾：停在原地不动 */
                *next_x = -1;
                *next_y = -1;
                return;
            }
        }
        else if (x == max_x)
        {
            /* 行末：回到同行 X=2 */
            *next_x = 2;
            *next_y = y;
        }
        else if (x == 1)
        {
            /* 回退到底：开始正向递增 */
            *next_x = 2;
            *next_y = y;
        }
        else
        {
            /* 正向递增中 */
            *next_x = x + 1;
            *next_y = y;
        }
    }

    g_last_x = x;
    g_last_y = y;
}
