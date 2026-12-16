#include "position_data_store.h"

#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

#ifdef _WIN32
#include <io.h>
#include <process.h>
#include <windows.h>
#define PDS_GETPID() ((unsigned long)_getpid())
#define PDS_OPEN_EXCL(path) _open((path), _O_WRONLY | _O_CREAT | _O_EXCL | _O_BINARY, _S_IREAD | _S_IWRITE)
#define PDS_CLOSE(fd) _close(fd)
#define PDS_WRITE(fd, buf, len) _write((fd), (buf), (unsigned int)(len))
#define PDS_FSYNC(fd) _commit(fd)
#define PDS_FILENO(fp) _fileno(fp)
#define PDS_FCHMOD(fd) (0)
static int PdsAtomicRename(const char* from, const char* to)
{
    return MoveFileExA(from, to, MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH) ? 0 : -1;
}
#else
#include <unistd.h>
extern int fileno(FILE* stream);
extern int fsync(int fd);
#define PDS_GETPID() ((unsigned long)getpid())
#define PDS_OPEN_EXCL(path) open((path), O_WRONLY | O_CREAT | O_EXCL, 0600)
#define PDS_CLOSE(fd) close(fd)
#define PDS_WRITE(fd, buf, len) write((fd), (buf), (len))
#define PDS_FSYNC(fd) fsync(fd)
#define PDS_FILENO(fp) fileno(fp)
#define PDS_FCHMOD(fd) fchmod((fd), 0666)
static int PdsAtomicRename(const char* from, const char* to)
{
    return rename(from, to);
}
#endif

#ifndef POSITION_STORE_NO_MYSQL
#include <mysql/mysql.h>
#endif

#include "local_task_config.h"
#include "../common/csv_utils.h"
#include "../common/log.h"
#include "../common/time_utils.h"

#define PDS_CSV_LINE_MAX 512
#define PDS_CODE_LEN 32
#define PDS_PALLET_ID_LEN 64
#define PDS_DB_TABLE_TOKEN "{db_table}"
#define PDS_DB_TIMEOUT_SEC 3

typedef struct {
    char code[PDS_CODE_LEN];
    int distance_x;
    int distance_y;
    int state;                          // 0 空，1 PES预约中，2 有货
    int junction;                       // 1 转弯板，0 普通点位
    int location;                       // 1 允许放货储位，0 非货位
    int rssi;                           // POSITION_DATA_RSSI_INVALID 表示未采集
    char pallet_id[PDS_PALLET_ID_LEN];  // 对应数据库 barcode；空串表示无绑定
    int reserved;                       // 动作受理/写库期间短时预占
} PointRec;

typedef struct {
    char code[PDS_CODE_LEN];
    int state;
    int location;
    int has_location;
    char pallet_id[PDS_PALLET_ID_LEN];
    int has_pallet;
} DbStateSnap;

static pthread_mutex_t g_store_mutex = PTHREAD_MUTEX_INITIALIZER;
static PointRec* g_points = NULL;
static int g_point_count = 0;
static int g_point_cap = 0;
static int g_inited = 0;
static int g_local_task_active = 0;
static char g_csv_file[256] = "position_data.csv";
static PositionDataDbConfig g_db_cfg;

static int CopyText(char* dst, size_t dst_size, const char* src)
{
    int written;
    if (!dst || dst_size == 0 || !src)
        return 0;
    written = snprintf(dst, dst_size, "%s", src);
    return written >= 0 && written < (int)dst_size;
}

static int TextIsSafeCsvField(const char* text)
{
    return text && !strchr(text, ',') && !strchr(text, '\r') && !strchr(text, '\n');
}

// 裁剪条码首尾空格/Tab，防止数据库定长填充空白导致出库匹配失败。
static int TrimBarcodeCopy(const char* src, char* dst, size_t dst_size)
{
    const char* start;
    const char* end;
    size_t len;

    if (!dst || dst_size == 0)
        return 0;
    if (!src)
    {
        dst[0] = '\0';
        return 1;
    }
    start = src;
    while (*start == ' ' || *start == '\t')
        ++start;
    end = start + strlen(start);
    while (end > start && (end[-1] == ' ' || end[-1] == '\t'))
        --end;
    len = (size_t)(end - start);
    if (len >= dst_size)
        return 0;
    if (len > 0)
        memcpy(dst, start, len);
    dst[len] = '\0';
    return TextIsSafeCsvField(dst);
}

static void BuildPointCode(unsigned int x, unsigned int y, unsigned int z,
                           char* buf, size_t buf_len)
{
    snprintf(buf, buf_len, "%u/%u/%u", x, y, z);
}

static int ParsePointCode(const char* code, int* x, int* y, int* z)
{
    int px, py, pz;
    char tail;
    if (!code || !x || !y || !z)
        return 0;
    if (sscanf(code, "%d/%d/%d%c", &px, &py, &pz, &tail) != 3)
        return 0;
    *x = px;
    *y = py;
    *z = pz;
    return 1;
}

static int ComparePointRec(const void* lhs, const void* rhs)
{
    const PointRec* a = (const PointRec*)lhs;
    const PointRec* b = (const PointRec*)rhs;
    int ax, ay, az, bx, by, bz;
    int a_ok = ParsePointCode(a->code, &ax, &ay, &az);
    int b_ok = ParsePointCode(b->code, &bx, &by, &bz);

    if (a_ok && b_ok)
    {
        if (ax != bx) return ax - bx;
        if (ay != by) return ay - by;
        if (az != bz) return az - bz;
    }
    else if (a_ok != b_ok)
    {
        return a_ok ? -1 : 1;
    }
    return strcmp(a->code, b->code);
}

static void SortPointArray(PointRec* arr, int count)
{
    if (arr && count > 1)
        qsort(arr, (size_t)count, sizeof(PointRec), ComparePointRec);
}

static int FindPointInArray(const PointRec* arr, int count, const char* code)
{
    int i;
    for (i = 0; i < count; ++i)
    {
        if (strcmp(arr[i].code, code) == 0)
            return i;
    }
    return -1;
}

static int AppendPointToArray(PointRec** arr, int* count, int* cap,
                              const char* code, int dx, int dy,
                              int state, int junction, int location, int rssi,
                              const char* pallet_id)
{
    PointRec* rec;
    if (!code || !*code || strlen(code) >= PDS_CODE_LEN || !pallet_id ||
        strlen(pallet_id) >= PDS_PALLET_ID_LEN || !TextIsSafeCsvField(pallet_id) ||
        (location != 0 && location != 1) ||
        (state == 0 && pallet_id[0]))
        return 0;

    if (*count >= *cap)
    {
        int new_cap = *cap ? (*cap * 2) : 64;
        PointRec* next = (PointRec*)realloc(*arr, (size_t)new_cap * sizeof(PointRec));
        if (!next)
            return 0;
        *arr = next;
        *cap = new_cap;
    }

    rec = &(*arr)[(*count)++];
    memset(rec, 0, sizeof(*rec));
    CopyText(rec->code, sizeof(rec->code), code);
    rec->distance_x = dx;
    rec->distance_y = dy;
    rec->state = state;
    rec->junction = junction;
    rec->location = location;
    rec->rssi = rssi;
    CopyText(rec->pallet_id, sizeof(rec->pallet_id), pallet_id);
    rec->reserved = 0;
    return 1;
}

static void StripUtf8Bom(char* line)
{
    if ((unsigned char)line[0] == 0xEF &&
        (unsigned char)line[1] == 0xBB &&
        (unsigned char)line[2] == 0xBF)
    {
        memmove(line, line + 3, strlen(line + 3) + 1);
    }
}

// 解析本地 CSV（兼容 5/6/7/8 列）到临时数组。
static PositionDataResult LoadCsvToArray(const char* file,
                                         PointRec** out_arr,
                                         int* out_count,
                                         int* out_cap,
                                         char* err_buf,
                                         size_t err_size)
{
    FILE* fp;
    char line[PDS_CSV_LINE_MAX];
    PointRec* arr = NULL;
    int count = 0;
    int cap = 0;
    int expected_cols = 0;
    unsigned long line_no = 1;

    *out_arr = NULL;
    *out_count = 0;
    *out_cap = 0;
    if (err_buf && err_size > 0) err_buf[0] = '\0';

    if (!file || !*file)
        return POSITION_DATA_INVALID_DATA;

    fp = fopen(file, "r");
    if (!fp)
    {
        if (err_buf && err_size > 0)
            snprintf(err_buf, err_size, "无法打开 %s: %s", file, strerror(errno));
        return POSITION_DATA_IO_RETRYABLE;
    }

    if (!fgets(line, sizeof(line), fp))
    {
        fclose(fp);
        if (err_buf && err_size > 0)
            snprintf(err_buf, err_size, "点位文件为空: %s", file);
        return POSITION_DATA_INVALID_DATA;
    }

    StripUtf8Bom(line);
    line[strcspn(line, "\r\n")] = '\0';
    if (strcmp(line, "xyz,distance_x,distance_y,state,junction") == 0)
        expected_cols = 5;
    else if (strcmp(line, "xyz,distance_x,distance_y,state,junction,RSSI") == 0)
        expected_cols = 6;
    else if (strcmp(line, "xyz,distance_x,distance_y,state,junction,RSSI,pallet_id") == 0)
        expected_cols = 7;
    else if (strcmp(line, "xyz,distance_x,distance_y,state,junction,RSSI,pallet_id,location") == 0)
        expected_cols = 8;
    else
    {
        fclose(fp);
        if (err_buf && err_size > 0)
            snprintf(err_buf, err_size, "点位文件表头不合法: %s", line);
        return POSITION_DATA_INVALID_DATA;
    }

    while (fgets(line, sizeof(line), fp))
    {
        char* fields[10];
        int fcount;
        int x, y, z, dx, dy, state, junction, location;
        int rssi = POSITION_DATA_RSSI_INVALID;
        char trimmed_pallet[PDS_PALLET_ID_LEN] = "";
        char norm_code[PDS_CODE_LEN];

        ++line_no;
        if (!strchr(line, '\n') && !feof(fp))
        {
            if (err_buf && err_size > 0)
                snprintf(err_buf, err_size, "第 %lu 行超长", line_no);
            free(arr);
            fclose(fp);
            return POSITION_DATA_INVALID_DATA;
        }
        line[strcspn(line, "\r\n")] = '\0';
        if (!line[0])
            continue;

        fcount = CsvSplitLine(line, fields, 10);
        if (fcount != expected_cols ||
            !ParsePointCode(fields[0], &x, &y, &z) ||
            x < 0 || x > 255 || y < 0 || y > 255 || z < 0 || z > 255 ||
            !CsvParseInt(fields[1], &dx) ||
            !CsvParseInt(fields[2], &dy) ||
            !CsvParseInt(fields[3], &state) || (state != 0 && state != 1 && state != 2) ||
            !CsvParseInt(fields[4], &junction) || (junction != 0 && junction != 1))
        {
            if (err_buf && err_size > 0)
                snprintf(err_buf, err_size, "第 %lu 行基础字段非法", line_no);
            free(arr);
            fclose(fp);
            return POSITION_DATA_INVALID_DATA;
        }

        location = (junction == 0) ? 1 : 0;
        if (expected_cols >= 6 && fields[5][0])
        {
            if (!CsvParseInt(fields[5], &rssi))
            {
                if (err_buf && err_size > 0)
                    snprintf(err_buf, err_size, "第 %lu 行 RSSI 非法", line_no);
                free(arr);
                fclose(fp);
                return POSITION_DATA_INVALID_DATA;
            }
        }
        if (expected_cols >= 7)
        {
            if (!TrimBarcodeCopy(fields[6], trimmed_pallet, sizeof(trimmed_pallet)))
            {
                if (err_buf && err_size > 0)
                    snprintf(err_buf, err_size, "第 %lu 行托盘号过长或非法", line_no);
                free(arr);
                fclose(fp);
                return POSITION_DATA_INVALID_DATA;
            }
            if (state == 0 && trimmed_pallet[0])
            {
                if (err_buf && err_size > 0)
                    snprintf(err_buf, err_size, "第 %lu 行空货位不能绑定托盘", line_no);
                free(arr);
                fclose(fp);
                return POSITION_DATA_INVALID_DATA;
            }
        }
        if (expected_cols >= 8)
        {
            if (!CsvParseInt(fields[7], &location) || (location != 0 && location != 1))
            {
                if (err_buf && err_size > 0)
                    snprintf(err_buf, err_size, "第 %lu 行 location 非法", line_no);
                free(arr);
                fclose(fp);
                return POSITION_DATA_INVALID_DATA;
            }
        }

        BuildPointCode((unsigned int)x, (unsigned int)y, (unsigned int)z,
                       norm_code, sizeof(norm_code));
        if (FindPointInArray(arr, count, norm_code) >= 0 ||
            !AppendPointToArray(&arr, &count, &cap, norm_code, dx, dy,
                                state, junction, location, rssi, trimmed_pallet))
        {
            if (err_buf && err_size > 0)
                snprintf(err_buf, err_size, "第 %lu 行点位重复或写入内存失败", line_no);
            free(arr);
            fclose(fp);
            return POSITION_DATA_INVALID_DATA;
        }
    }

    fclose(fp);
    if (count == 0)
    {
        free(arr);
        if (err_buf && err_size > 0)
            snprintf(err_buf, err_size, "点位文件无有效数据行");
        return POSITION_DATA_INVALID_DATA;
    }

    SortPointArray(arr, count);
    *out_arr = arr;
    *out_count = count;
    *out_cap = cap;
    return POSITION_DATA_OK;
}

// 原子写出标准 8 列 CSV（调用方必须已持有 g_store_mutex）。
static int WriteCsvLocked(const char* file)
{
    char tmp_file[320];
    FILE* fp;
    int fd;
    int i;

    if (!file || !*file)
        return 0;
    if (snprintf(tmp_file, sizeof(tmp_file), "%s.tmp", file) >= (int)sizeof(tmp_file))
        return 0;

    SortPointArray(g_points, g_point_count);

    fp = fopen(tmp_file, "w");
    if (!fp)
        return 0;

    if (fprintf(fp, "xyz,distance_x,distance_y,state,junction,RSSI,pallet_id,location\n") < 0)
        goto write_fail;

    for (i = 0; i < g_point_count; ++i)
    {
        if (fprintf(fp, "%s,%d,%d,%d,%d,",
                    g_points[i].code,
                    g_points[i].distance_x,
                    g_points[i].distance_y,
                    g_points[i].state,
                    g_points[i].junction) < 0)
            goto write_fail;

        if (g_points[i].rssi != POSITION_DATA_RSSI_INVALID &&
            fprintf(fp, "%d", g_points[i].rssi) < 0)
            goto write_fail;

        if (fprintf(fp, ",%s,%d\n", g_points[i].pallet_id, g_points[i].location) < 0)
            goto write_fail;
    }

    if (fflush(fp) != 0)
        goto write_fail;

    fd = PDS_FILENO(fp);
    if (fd < 0 || PDS_FCHMOD(fd) != 0 || PDS_FSYNC(fd) != 0)
        goto write_fail;

    if (fclose(fp) != 0)
    {
        remove(tmp_file);
        return 0;
    }

    if (PdsAtomicRename(tmp_file, file) != 0)
    {
        remove(tmp_file);
        return 0;
    }
    return 1;

write_fail:
    fclose(fp);
    remove(tmp_file);
    return 0;
}

// 合并旧 CSV 中的历史 RSSI 到新点位数组中。
static void MergeRssiFromCsvIntoArray(const char* file, PointRec* arr, int count)
{
    PointRec* old_arr = NULL;
    int old_count = 0;
    int old_cap = 0;
    int i;

    if (!file || !*file || !arr || count <= 0)
        return;
    if (LoadCsvToArray(file, &old_arr, &old_count, &old_cap, NULL, 0) != POSITION_DATA_OK)
        return;

    for (i = 0; i < old_count; ++i)
    {
        int idx;
        if (old_arr[i].rssi == POSITION_DATA_RSSI_INVALID)
            continue;
        idx = FindPointInArray(arr, count, old_arr[i].code);
        if (idx >= 0 &&
            arr[idx].distance_x == old_arr[i].distance_x &&
            arr[idx].distance_y == old_arr[i].distance_y)
        {
            arr[idx].rssi = old_arr[i].rssi;
        }
    }
    free(old_arr);
}

#ifndef POSITION_STORE_NO_MYSQL
static void BuildQuotedTableName(const char* raw_table, char* out, size_t out_size)
{
    size_t pos = 0;
    const char* p = raw_table;
    if (out_size < 3) return;
    out[pos++] = '`';
    while (*p && pos + 3 < out_size)
    {
        if (*p == '`') out[pos++] = '`';
        out[pos++] = *p++;
    }
    out[pos++] = '`';
    out[pos] = '\0';
}

static int BuildPointQuerySql(const PositionDataDbConfig* cfg, char* query, size_t capacity)
{
    const char* marker;
    char quoted_table[2 * sizeof(cfg->db_table) + 4];
    int written;

    if (!cfg || !cfg->point_query[0] || !cfg->db_table[0])
        return 0;
    marker = strstr(cfg->point_query, PDS_DB_TABLE_TOKEN);
    if (!marker || strstr(marker + sizeof(PDS_DB_TABLE_TOKEN) - 1, PDS_DB_TABLE_TOKEN))
        return 0;
    BuildQuotedTableName(cfg->db_table, quoted_table, sizeof(quoted_table));
    written = snprintf(query, capacity, "%.*s%s%s",
                       (int)(marker - cfg->point_query),
                       cfg->point_query,
                       quoted_table,
                       marker + sizeof(PDS_DB_TABLE_TOKEN) - 1);
    return written > 0 && (size_t)written < capacity;
}

static MYSQL* OpenDbConnection(const PositionDataDbConfig* cfg)
{
    MYSQL* conn = mysql_init(NULL);
    unsigned int timeout_sec = PDS_DB_TIMEOUT_SEC;
    if (!conn)
        return NULL;
    mysql_options(conn, MYSQL_OPT_CONNECT_TIMEOUT, &timeout_sec);
    mysql_options(conn, MYSQL_OPT_READ_TIMEOUT, &timeout_sec);
    mysql_options(conn, MYSQL_OPT_WRITE_TIMEOUT, &timeout_sec);
    if (!mysql_real_connect(conn, cfg->db_host, cfg->db_user,
                            cfg->db_password, cfg->db_name,
                            (unsigned int)cfg->db_port, NULL, 0))
    {
        LOG_ERROR("[position_store] MySQL 连接失败: %s", mysql_error(conn));
        mysql_close(conn);
        mysql_thread_end();
        return NULL;
    }
    return conn;
}

// 将本地提交的 state 与 barcode 同步写回 gb_resource_position（锁外调用）。
static int DbUpdatePointBinding(const PositionDataDbConfig* cfg,
                                const char* code,
                                int new_state,
                                const char* new_pallet_id)
{
    MYSQL* conn;
    char quoted_table[2 * sizeof(cfg->db_table) + 4];
    char escaped_code[PDS_CODE_LEN * 2 + 1];
    char escaped_pallet[PDS_PALLET_ID_LEN * 2 + 1];
    char sql[1024];
    const char* barcode_val = (new_state == 2 && new_pallet_id) ? new_pallet_id : "";

    conn = OpenDbConnection(cfg);
    if (!conn)
        return 0;

    BuildQuotedTableName(cfg->db_table, quoted_table, sizeof(quoted_table));
    mysql_real_escape_string(conn, escaped_code, code, (unsigned long)strlen(code));
    mysql_real_escape_string(conn, escaped_pallet, barcode_val, (unsigned long)strlen(barcode_val));

    if (snprintf(sql, sizeof(sql),
                 "UPDATE %s SET state = %d, barcode = '%s' WHERE xyz = '%s'",
                 quoted_table, new_state, escaped_pallet, escaped_code) >= (int)sizeof(sql))
    {
        mysql_close(conn);
        mysql_thread_end();
        return 0;
    }

    if (mysql_query(conn, sql) != 0)
    {
        LOG_ERROR("[position_store] MySQL 写回失败(point=%s): %s", code, mysql_error(conn));
        mysql_close(conn);
        mysql_thread_end();
        return 0;
    }

    mysql_close(conn);
    mysql_thread_end();
    LOG_INFO("[position_store] MySQL 已写回: table=%s, xyz=%s, state=%d, barcode='%s'",
             cfg->db_table, code, new_state, barcode_val);
    return 1;
}

static int SyncFromDbInternal(int only_states, int force_during_local_task)
{
    PositionDataDbConfig cfg;
    char csv_path[sizeof(g_csv_file)];
    char query[sizeof(cfg.point_query) + 2 * sizeof(cfg.db_table) + 8];
    MYSQL* conn = NULL;
    MYSQL_RES* res = NULL;
    MYSQL_ROW row;
    unsigned int num_fields;
    PointRec* full_points = NULL;
    int full_count = 0;
    int full_cap = 0;
    DbStateSnap* snaps = NULL;
    int snap_count = 0;
    int snap_cap = 0;
    int success = 0;

    pthread_mutex_lock(&g_store_mutex);
    if (!g_db_cfg.enabled)
    {
        pthread_mutex_unlock(&g_store_mutex);
        return 0;
    }
    if (only_states && !g_inited)
    {
        pthread_mutex_unlock(&g_store_mutex);
        return 0;
    }
    if (only_states && g_local_task_active && !force_during_local_task)
    {
        pthread_mutex_unlock(&g_store_mutex);
        return 1;
    }
    cfg = g_db_cfg;
    CopyText(csv_path, sizeof(csv_path), g_csv_file);
    pthread_mutex_unlock(&g_store_mutex);

    if (!BuildPointQuerySql(&cfg, query, sizeof(query)))
    {
        LOG_ERROR("[position_store] point_query 模板无效");
        return 0;
    }

    conn = OpenDbConnection(&cfg);
    if (!conn)
        return 0;

    if (mysql_query(conn, query) != 0)
    {
        LOG_ERROR("[position_store] MySQL 查询失败: %s", mysql_error(conn));
        goto cleanup;
    }

    res = mysql_store_result(conn);
    if (!res)
    {
        LOG_ERROR("[position_store] MySQL 获取结果集失败");
        goto cleanup;
    }

    num_fields = mysql_num_fields(res);
    if (num_fields != 5 && num_fields != 6 && num_fields != 7)
    {
        LOG_ERROR("[position_store] point_query 须返回 5、6 或 7 列(含 barcode/location)，实际=%u",
                  num_fields);
        goto cleanup;
    }

    while ((row = mysql_fetch_row(res)) != NULL)
    {
        int x, y, z, dx, dy, state, junction, location;
        char norm_code[PDS_CODE_LEN];
        char barcode_buf[PDS_PALLET_ID_LEN] = "";

        if (!row[0] || !ParsePointCode(row[0], &x, &y, &z) ||
            x < 0 || x > 255 || y < 0 || y > 255 || z < 0 || z > 255 ||
            !CsvParseInt(row[1], &dx) || !CsvParseInt(row[2], &dy) ||
            !CsvParseInt(row[3], &state) || (state != 0 && state != 1 && state != 2) ||
            !CsvParseInt(row[4], &junction) || (junction != 0 && junction != 1))
        {
            LOG_ERROR("[position_store] MySQL 返回非法点位行: xyz=%s",
                      row[0] ? row[0] : "(null)");
            goto cleanup;
        }

        location = (junction == 0) ? 1 : 0;
        if (num_fields >= 6 && row[5] && state != 0)
        {
            if (!TrimBarcodeCopy(row[5], barcode_buf, sizeof(barcode_buf)))
                barcode_buf[0] = '\0';
        }
        if (num_fields >= 7)
        {
            if (!row[6] || !CsvParseInt(row[6], &location) ||
                (location != 0 && location != 1))
            {
                LOG_ERROR("[position_store] MySQL 返回非法 location 值: xyz=%s",
                          row[0] ? row[0] : "(null)");
                goto cleanup;
            }
        }

        BuildPointCode((unsigned int)x, (unsigned int)y, (unsigned int)z,
                       norm_code, sizeof(norm_code));

        if (!only_states)
        {
            if (FindPointInArray(full_points, full_count, norm_code) >= 0 ||
                !AppendPointToArray(&full_points, &full_count, &full_cap,
                                    norm_code, dx, dy, state, junction, location,
                                    POSITION_DATA_RSSI_INVALID, barcode_buf))
            {
                LOG_ERROR("[position_store] 点位重复或内存不足: %s", norm_code);
                goto cleanup;
            }
        }
        else
        {
            if (snap_count >= snap_cap)
            {
                int next_cap = snap_cap ? (snap_cap * 2) : 64;
                DbStateSnap* next = (DbStateSnap*)realloc(
                    snaps, (size_t)next_cap * sizeof(DbStateSnap));
                if (!next)
                    goto cleanup;
                snaps = next;
                snap_cap = next_cap;
            }
            CopyText(snaps[snap_count].code, sizeof(snaps[snap_count].code), norm_code);
            snaps[snap_count].state = state;
            snaps[snap_count].location = location;
            snaps[snap_count].has_location = (num_fields >= 7);
            CopyText(snaps[snap_count].pallet_id, sizeof(snaps[snap_count].pallet_id), barcode_buf);
            snaps[snap_count].has_pallet = (num_fields >= 6);
            ++snap_count;
        }
    }

    if (!only_states)
    {
        if (full_count == 0)
        {
            LOG_ERROR("[position_store] MySQL 点位表为空");
            goto cleanup;
        }
        SortPointArray(full_points, full_count);
        MergeRssiFromCsvIntoArray(csv_path, full_points, full_count);

        pthread_mutex_lock(&g_store_mutex);
        {
            PointRec* old_pts = g_points;
            int old_cnt = g_point_count;
            int old_cap = g_point_cap;
            int old_init = g_inited;
            g_points = full_points;
            g_point_count = full_count;
            g_point_cap = full_cap;
            g_inited = 1;
            if (WriteCsvLocked(g_csv_file))
            {
                free(old_pts);
                full_points = NULL;
                success = 1;
                LOG_INFO("[position_store] MySQL 初始同步完成，点位数=%d", g_point_count);
            }
            else
            {
                g_points = old_pts;
                g_point_count = old_cnt;
                g_point_cap = old_cap;
                g_inited = old_init;
                LOG_ERROR("[position_store] MySQL 初始同步写 CSV 失败，保留原状态");
            }
        }
        pthread_mutex_unlock(&g_store_mutex);
    }
    else
    {
        int i;
        int changes = 0;
        pthread_mutex_lock(&g_store_mutex);
        if (!g_inited || (g_local_task_active && !force_during_local_task))
        {
            pthread_mutex_unlock(&g_store_mutex);
            success = 1;
            goto cleanup;
        }
        for (i = 0; i < g_point_count; ++i)
        {
            if (g_points[i].reserved)
            {
                pthread_mutex_unlock(&g_store_mutex);
                LOG_DEBUG("[position_store] 存在预占点位，跳过本轮 DB 状态同步");
                success = 1;
                goto cleanup;
            }
        }
        if (snap_count != g_point_count)
        {
            pthread_mutex_unlock(&g_store_mutex);
            LOG_ERROR("[position_store] MySQL 点位数量变化(%d != %d)，跳过刷新",
                      snap_count, g_point_count);
            goto cleanup;
        }
        {
            PointRec* backup = (PointRec*)malloc((size_t)g_point_count * sizeof(PointRec));
            if (!backup)
            {
                pthread_mutex_unlock(&g_store_mutex);
                goto cleanup;
            }
            memcpy(backup, g_points, (size_t)g_point_count * sizeof(PointRec));
            for (i = 0; i < snap_count; ++i)
            {
                int idx = FindPointInArray(g_points, g_point_count, snaps[i].code);
                if (idx < 0)
                {
                    memcpy(g_points, backup, (size_t)g_point_count * sizeof(PointRec));
                    free(backup);
                    pthread_mutex_unlock(&g_store_mutex);
                    LOG_ERROR("[position_store] MySQL 点位集合变化: %s", snaps[i].code);
                    goto cleanup;
                }
                if (g_points[idx].state != snaps[i].state)
                {
                    g_points[idx].state = snaps[i].state;
                    ++changes;
                }
                if (snaps[i].has_location && g_points[idx].location != snaps[i].location)
                {
                    g_points[idx].location = snaps[i].location;
                    ++changes;
                }
                if (snaps[i].state == 0)
                {
                    if (g_points[idx].pallet_id[0] != '\0')
                    {
                        g_points[idx].pallet_id[0] = '\0';
                        ++changes;
                    }
                }
                else if (snaps[i].has_pallet &&
                         strcmp(g_points[idx].pallet_id, snaps[i].pallet_id) != 0)
                {
                    CopyText(g_points[idx].pallet_id, sizeof(g_points[idx].pallet_id),
                             snaps[i].pallet_id);
                    ++changes;
                }
            }
            if (changes == 0)
            {
                free(backup);
                pthread_mutex_unlock(&g_store_mutex);
                success = 1;
                goto cleanup;
            }
            if (WriteCsvLocked(g_csv_file))
            {
                free(backup);
                pthread_mutex_unlock(&g_store_mutex);
                LOG_INFO("[position_store] MySQL 状态刷新完成，变更项=%d", changes);
                success = 1;
                goto cleanup;
            }
            memcpy(g_points, backup, (size_t)g_point_count * sizeof(PointRec));
            free(backup);
            pthread_mutex_unlock(&g_store_mutex);
            LOG_ERROR("[position_store] MySQL 状态刷新写盘失败，已回滚");
        }
    }

cleanup:
    free(full_points);
    free(snaps);
    if (res) mysql_free_result(res);
    if (conn)
    {
        mysql_close(conn);
        mysql_thread_end();
    }
    return success;
}
#else
static int DbUpdatePointBinding(const PositionDataDbConfig* cfg,
                                const char* code,
                                int new_state,
                                const char* new_pallet_id)
{
    (void)cfg; (void)code; (void)new_state; (void)new_pallet_id;
    return 1;
}

static int SyncFromDbInternal(int only_states, int force_during_local_task)
{
    (void)only_states; (void)force_during_local_task;
    return 0;
}
#endif

void PositionDataConfigureDb(const PositionDataDbConfig* cfg)
{
    pthread_mutex_lock(&g_store_mutex);
    if (cfg && cfg->enabled)
        g_db_cfg = *cfg;
    else
        memset(&g_db_cfg, 0, sizeof(g_db_cfg));
    pthread_mutex_unlock(&g_store_mutex);
}

int PositionDataIsDbConfigured(void)
{
    int enabled;
    pthread_mutex_lock(&g_store_mutex);
    enabled = g_db_cfg.enabled;
    pthread_mutex_unlock(&g_store_mutex);
    return enabled;
}

int PositionDataInitFromCsv(const char* csv_file)
{
    PointRec* arr = NULL;
    int count = 0;
    int cap = 0;
    char err[256] = {0};
    PositionDataResult res;
    const char* path = (csv_file && *csv_file) ? csv_file : "position_data.csv";

    res = LoadCsvToArray(path, &arr, &count, &cap, err, sizeof(err));
    if (res != POSITION_DATA_OK)
    {
        if (res != POSITION_DATA_IO_RETRYABLE)
            LOG_WARN("[position_store] 本地点位表加载跳过(%s): %s", path, err);
        return 0;
    }

    pthread_mutex_lock(&g_store_mutex);
    free(g_points);
    g_points = arr;
    g_point_count = count;
    g_point_cap = cap;
    g_inited = 1;
    CopyText(g_csv_file, sizeof(g_csv_file), path);
    pthread_mutex_unlock(&g_store_mutex);

    LOG_INFO("[position_store] 已从本地 CSV 加载 %d 个点位: %s", count, path);
    return 1;
}

int PositionDataInitOrSync(const char* csv_file)
{
    const char* path = (csv_file && *csv_file) ? csv_file : "position_data.csv";
    int has_db;

    pthread_mutex_lock(&g_store_mutex);
    CopyText(g_csv_file, sizeof(g_csv_file), path);
    has_db = g_db_cfg.enabled;
    pthread_mutex_unlock(&g_store_mutex);

    if (has_db && SyncFromDbInternal(0, 1))
        return 1;

    if (has_db)
        LOG_WARN("[position_store] MySQL 初始同步失败，尝试降级加载本地 CSV: %s", path);
    return PositionDataInitFromCsv(path);
}

int PositionDataEnsureInitializedFromCsv(const char* csv_file)
{
    if (PositionDataIsInitialized())
        return 1;
    return PositionDataInitFromCsv(csv_file);
}

int PositionDataIsInitialized(void)
{
    int inited;
    pthread_mutex_lock(&g_store_mutex);
    inited = g_inited;
    pthread_mutex_unlock(&g_store_mutex);
    return inited;
}

void PositionDataClose(void)
{
    pthread_mutex_lock(&g_store_mutex);
    free(g_points);
    g_points = NULL;
    g_point_count = 0;
    g_point_cap = 0;
    g_inited = 0;
    g_local_task_active = 0;
    pthread_mutex_unlock(&g_store_mutex);
}

int PositionDataHasPoint(unsigned int x, unsigned int y, unsigned int z)
{
    char code[PDS_CODE_LEN];
    int found;
    BuildPointCode(x, y, z, code, sizeof(code));
    pthread_mutex_lock(&g_store_mutex);
    found = g_inited && FindPointInArray(g_points, g_point_count, code) >= 0;
    pthread_mutex_unlock(&g_store_mutex);
    return found;
}

void PositionDataSetLocalTaskActive(int active)
{
    pthread_mutex_lock(&g_store_mutex);
    g_local_task_active = active ? 1 : 0;
    pthread_mutex_unlock(&g_store_mutex);
}

int PositionDataSyncFromDb(int only_states)
{
    return SyncFromDbInternal(only_states, 0);
}

int PositionDataSyncBeforeLocalTask(void)
{
    if (!PositionDataIsDbConfigured())
        return 1;
    if (!PositionDataIsInitialized())
        return SyncFromDbInternal(0, 1);
    return SyncFromDbInternal(1, 1);
}

int PositionDataUpdateRssi(unsigned int x, unsigned int y, unsigned int z, int rssi)
{
    char code[PDS_CODE_LEN];
    int idx;
    int old_rssi;
    int ok = 0;

    if (rssi == POSITION_DATA_RSSI_INVALID)
        return 0;
    BuildPointCode(x, y, z, code, sizeof(code));

    pthread_mutex_lock(&g_store_mutex);
    if (!g_inited)
    {
        pthread_mutex_unlock(&g_store_mutex);
        return 0;
    }
    idx = FindPointInArray(g_points, g_point_count, code);
    if (idx < 0)
    {
        pthread_mutex_unlock(&g_store_mutex);
        LOG_WARN("[position_store] RSSI 到位点不在点位表中: %s", code);
        return 0;
    }
    old_rssi = g_points[idx].rssi;
    g_points[idx].rssi = rssi;
    if (WriteCsvLocked(g_csv_file))
    {
        ok = 1;
    }
    else
    {
        g_points[idx].rssi = old_rssi;
    }
    pthread_mutex_unlock(&g_store_mutex);
    return ok;
}

void PositionDataRecordPesAction(unsigned int x, unsigned int y, unsigned int z, int is_pickup)
{
    char code[PDS_CODE_LEN];
    int idx;
    int target_state = is_pickup ? 0 : 2;
    int old_state;
    char old_pallet[PDS_PALLET_ID_LEN];

    BuildPointCode(x, y, z, code, sizeof(code));
    pthread_mutex_lock(&g_store_mutex);
    if (!g_inited)
    {
        pthread_mutex_unlock(&g_store_mutex);
        return;
    }
    idx = FindPointInArray(g_points, g_point_count, code);
    if (idx < 0 || g_points[idx].reserved)
    {
        pthread_mutex_unlock(&g_store_mutex);
        return;
    }
    if (g_points[idx].state == target_state && g_points[idx].pallet_id[0] == '\0')
    {
        pthread_mutex_unlock(&g_store_mutex);
        return;
    }
    old_state = g_points[idx].state;
    CopyText(old_pallet, sizeof(old_pallet), g_points[idx].pallet_id);
    g_points[idx].state = target_state;
    g_points[idx].pallet_id[0] = '\0';
    if (!WriteCsvLocked(g_csv_file))
    {
        g_points[idx].state = old_state;
        CopyText(g_points[idx].pallet_id, sizeof(g_points[idx].pallet_id), old_pallet);
        LOG_WARN("[position_store] PES 动作更新本地 CSV 缓存失败: point=%s", code);
    }
    else
    {
        LOG_INFO("[position_store] PES %s完成，已更新本地 CSV 缓存: point=%s, state=%d",
                 is_pickup ? "取货" : "放货", code, target_state);
    }
    pthread_mutex_unlock(&g_store_mutex);
}

int PositionDataReservePointState(unsigned int x, unsigned int y, unsigned int z,
                                  int expected_state)
{
    char code[PDS_CODE_LEN];
    int idx;

    if ((expected_state != 0 && expected_state != 2) ||
        snprintf(code, sizeof(code), "%u/%u/%u", x, y, z) >= (int)sizeof(code))
        return 0;

    pthread_mutex_lock(&g_store_mutex);
    idx = g_inited ? FindPointInArray(g_points, g_point_count, code) : -1;
    if (idx < 0 || g_points[idx].state != expected_state || g_points[idx].reserved)
    {
        pthread_mutex_unlock(&g_store_mutex);
        return 0;
    }
    g_points[idx].reserved = 1;
    pthread_mutex_unlock(&g_store_mutex);
    return 1;
}

void PositionDataReleasePointStateReservation(unsigned int x, unsigned int y,
                                              unsigned int z)
{
    char code[PDS_CODE_LEN];
    int idx;

    if (snprintf(code, sizeof(code), "%u/%u/%u", x, y, z) >= (int)sizeof(code))
        return;
    pthread_mutex_lock(&g_store_mutex);
    idx = g_inited ? FindPointInArray(g_points, g_point_count, code) : -1;
    if (idx >= 0)
        g_points[idx].reserved = 0;
    pthread_mutex_unlock(&g_store_mutex);
}

int PositionDataGetPointState(unsigned int x, unsigned int y, unsigned int z,
                              int* out_state, int* out_junction)
{
    char code[PDS_CODE_LEN];
    int idx;

    if ((!out_state && !out_junction) ||
        snprintf(code, sizeof(code), "%u/%u/%u", x, y, z) >= (int)sizeof(code))
        return 0;

    pthread_mutex_lock(&g_store_mutex);
    idx = g_inited ? FindPointInArray(g_points, g_point_count, code) : -1;
    if (idx < 0)
    {
        pthread_mutex_unlock(&g_store_mutex);
        return 0;
    }
    if (out_state) *out_state = g_points[idx].state;
    if (out_junction) *out_junction = g_points[idx].junction;
    pthread_mutex_unlock(&g_store_mutex);
    return 1;
}

int PositionDataGetPointLocation(unsigned int x, unsigned int y, unsigned int z,
                                 int* out_location)
{
    char code[PDS_CODE_LEN];
    int idx;

    if (!out_location ||
        snprintf(code, sizeof(code), "%u/%u/%u", x, y, z) >= (int)sizeof(code))
        return 0;

    pthread_mutex_lock(&g_store_mutex);
    idx = g_inited ? FindPointInArray(g_points, g_point_count, code) : -1;
    if (idx < 0)
    {
        pthread_mutex_unlock(&g_store_mutex);
        return 0;
    }
    *out_location = g_points[idx].location;
    pthread_mutex_unlock(&g_store_mutex);
    return 1;
}

int PositionDataGetPointBinding(unsigned int x, unsigned int y, unsigned int z,
                                int* out_state, int* out_junction,
                                char* out_pallet_id, size_t pallet_id_size)
{
    char code[PDS_CODE_LEN];
    int idx;

    if (!out_pallet_id || pallet_id_size == 0 ||
        snprintf(code, sizeof(code), "%u/%u/%u", x, y, z) >= (int)sizeof(code))
        return 0;

    pthread_mutex_lock(&g_store_mutex);
    idx = g_inited ? FindPointInArray(g_points, g_point_count, code) : -1;
    if (idx < 0 || !CopyText(out_pallet_id, pallet_id_size, g_points[idx].pallet_id))
    {
        pthread_mutex_unlock(&g_store_mutex);
        return 0;
    }
    if (out_state) *out_state = g_points[idx].state;
    if (out_junction) *out_junction = g_points[idx].junction;
    pthread_mutex_unlock(&g_store_mutex);
    return 1;
}

int PositionDataUpdatePointState(unsigned int x, unsigned int y, unsigned int z,
                                 int expected_state, int new_state)
{
    char code[PDS_CODE_LEN];
    int idx;
    int old_state;
    char old_pallet[PDS_PALLET_ID_LEN];
    PositionDataDbConfig db_cfg;
    int need_db_write = 0;

    if ((expected_state != 0 && expected_state != 2) ||
        (new_state != 0 && new_state != 2) ||
        snprintf(code, sizeof(code), "%u/%u/%u", x, y, z) >= (int)sizeof(code))
        return 0;

    // Step 1：加锁核对当前状态符合预期，并先设置短时预占防止并发改写。
    pthread_mutex_lock(&g_store_mutex);
    idx = g_inited ? FindPointInArray(g_points, g_point_count, code) : -1;
    if (idx < 0 || g_points[idx].reserved || g_points[idx].state != expected_state)
    {
        pthread_mutex_unlock(&g_store_mutex);
        return 0;
    }
    g_points[idx].reserved = 1;
    db_cfg = g_db_cfg;
    need_db_write = db_cfg.enabled && db_cfg.write_enabled &&
                    LocalTaskConfig_IsDbSyncWriteEnabled();
    pthread_mutex_unlock(&g_store_mutex);

    // Step 2：若后续启用了数据库写回，在锁外先写库；失败则释放预占直接返回。
    if (need_db_write && !DbUpdatePointBinding(&db_cfg, code, new_state, ""))
    {
        PositionDataReleasePointStateReservation(x, y, z);
        return 0;
    }

    // Step 3：更新内存状态并写回本地 CSV（先写临时文件再替换）；写盘失败则回滚内存。
    pthread_mutex_lock(&g_store_mutex);
    idx = g_inited ? FindPointInArray(g_points, g_point_count, code) : -1;
    if (idx < 0)
    {
        pthread_mutex_unlock(&g_store_mutex);
        return 0;
    }
    old_state = g_points[idx].state;
    CopyText(old_pallet, sizeof(old_pallet), g_points[idx].pallet_id);
    g_points[idx].state = new_state;
    if (new_state == 0)
        g_points[idx].pallet_id[0] = '\0';
    if (!WriteCsvLocked(g_csv_file))
    {
        g_points[idx].state = old_state;
        CopyText(g_points[idx].pallet_id, sizeof(g_points[idx].pallet_id), old_pallet);
        g_points[idx].reserved = 0;
        pthread_mutex_unlock(&g_store_mutex);
        return 0;
    }
    g_points[idx].reserved = 0;
    pthread_mutex_unlock(&g_store_mutex);
    return 1;
}

int PositionDataUpdatePointBinding(unsigned int x, unsigned int y, unsigned int z,
                                   int expected_state, const char* expected_pallet_id,
                                   int new_state, const char* new_pallet_id)
{
    char code[PDS_CODE_LEN];
    char old_pallet_id[PDS_PALLET_ID_LEN];
    int idx;
    int old_state;
    PositionDataDbConfig db_cfg;
    int need_db_write = 0;

    if (!expected_pallet_id || !new_pallet_id ||
        (expected_state != 0 && expected_state != 2) ||
        (new_state != 0 && new_state != 2) ||
        (new_state == 0 && new_pallet_id[0]) ||
        (new_state == 2 && !new_pallet_id[0]) ||
        strlen(expected_pallet_id) >= PDS_PALLET_ID_LEN ||
        strlen(new_pallet_id) >= PDS_PALLET_ID_LEN ||
        !TextIsSafeCsvField(expected_pallet_id) ||
        !TextIsSafeCsvField(new_pallet_id) ||
        snprintf(code, sizeof(code), "%u/%u/%u", x, y, z) >= (int)sizeof(code))
        return 0;

    // Step 1：加锁校验旧状态/托盘号匹配并短时预占该点位。
    pthread_mutex_lock(&g_store_mutex);
    idx = g_inited ? FindPointInArray(g_points, g_point_count, code) : -1;
    if (idx < 0 || g_points[idx].reserved ||
        g_points[idx].state != expected_state ||
        strcmp(g_points[idx].pallet_id, expected_pallet_id) != 0)
    {
        pthread_mutex_unlock(&g_store_mutex);
        LOG_ERROR("[position_store] 点位托盘绑定条件更新失败: point=%s", code);
        return 0;
    }
    g_points[idx].reserved = 1;
    db_cfg = g_db_cfg;
    need_db_write = db_cfg.enabled && db_cfg.write_enabled &&
                    LocalTaskConfig_IsDbSyncWriteEnabled();
    pthread_mutex_unlock(&g_store_mutex);

    // Step 2：若开启数据库双向同步，锁外先写回 MySQL；失败则不改本地 CSV，
    // 由上层进入 COMMIT 阶段补交，避免 DB 与 CSV 分叉且绝不重复机械动作。
    if (need_db_write && !DbUpdatePointBinding(&db_cfg, code, new_state, new_pallet_id))
    {
        PositionDataReleasePointStateReservation(x, y, z);
        return 0;
    }

    // Step 3：提交内存并原子写回本地 7 列 CSV。
    pthread_mutex_lock(&g_store_mutex);
    idx = g_inited ? FindPointInArray(g_points, g_point_count, code) : -1;
    if (idx < 0)
    {
        pthread_mutex_unlock(&g_store_mutex);
        return 0;
    }
    old_state = g_points[idx].state;
    CopyText(old_pallet_id, sizeof(old_pallet_id), g_points[idx].pallet_id);
    g_points[idx].state = new_state;
    CopyText(g_points[idx].pallet_id, sizeof(g_points[idx].pallet_id), new_pallet_id);
    if (!WriteCsvLocked(g_csv_file))
    {
        idx = FindPointInArray(g_points, g_point_count, code);
        if (idx >= 0)
        {
            g_points[idx].state = old_state;
            CopyText(g_points[idx].pallet_id, sizeof(g_points[idx].pallet_id), old_pallet_id);
            g_points[idx].reserved = 0;
        }
        pthread_mutex_unlock(&g_store_mutex);
        LOG_ERROR("[position_store] 点位托盘绑定写盘失败，已回滚: point=%s", code);
        return 0;
    }
    g_points[idx].reserved = 0;
    pthread_mutex_unlock(&g_store_mutex);
    LOG_INFO("[position_store] 点位托盘绑定已更新: point=%s, state=%d->%d, pallet=%s->%s",
             code, old_state, new_state, old_pallet_id, new_pallet_id);
    return 1;
}

PositionDataResult PositionDataReloadStatesDetailed(void)
{
    PointRec* new_points = NULL;
    int new_count = 0;
    int new_cap = 0;
    char csv_path[sizeof(g_csv_file)];
    char err_text[256] = {0};
    PositionDataResult res;
    int i;

    pthread_mutex_lock(&g_store_mutex);
    if (!g_inited || !g_csv_file[0])
    {
        pthread_mutex_unlock(&g_store_mutex);
        return POSITION_DATA_NOT_INITIALIZED;
    }
    for (i = 0; i < g_point_count; ++i)
    {
        if (g_points[i].reserved)
        {
            pthread_mutex_unlock(&g_store_mutex);
            LOG_ERROR("[position_store] 点位正在被预占，拒绝热加载");
            return POSITION_DATA_BUSY_RESERVED;
        }
    }
    CopyText(csv_path, sizeof(csv_path), g_csv_file);
    pthread_mutex_unlock(&g_store_mutex);

    res = LoadCsvToArray(csv_path, &new_points, &new_count, &new_cap,
                         err_text, sizeof(err_text));
    if (res != POSITION_DATA_OK)
    {
        LOG_ERROR("[position_store] 热加载 CSV 失败: %s", err_text);
        return res;
    }

    pthread_mutex_lock(&g_store_mutex);
    if (!g_inited)
    {
        free(new_points);
        pthread_mutex_unlock(&g_store_mutex);
        return POSITION_DATA_NOT_INITIALIZED;
    }
    for (i = 0; i < g_point_count; ++i)
    {
        if (g_points[i].reserved)
        {
            free(new_points);
            pthread_mutex_unlock(&g_store_mutex);
            return POSITION_DATA_BUSY_RESERVED;
        }
    }
    if (new_count != g_point_count)
    {
        free(new_points);
        pthread_mutex_unlock(&g_store_mutex);
        LOG_ERROR("[position_store] 热加载检测到点位数量变化，保留原表");
        return POSITION_DATA_TOPOLOGY_CHANGED;
    }
    for (i = 0; i < g_point_count; ++i)
    {
        int nidx = FindPointInArray(new_points, new_count, g_points[i].code);
        if (nidx < 0 ||
            new_points[nidx].distance_x != g_points[i].distance_x ||
            new_points[nidx].distance_y != g_points[i].distance_y ||
            new_points[nidx].junction != g_points[i].junction)
        {
            free(new_points);
            pthread_mutex_unlock(&g_store_mutex);
            LOG_ERROR("[position_store] 热加载检测到点位拓扑变化，保留原表");
            return POSITION_DATA_TOPOLOGY_CHANGED;
        }
        // 本地任务热加载只吸收 state 和托盘绑定；内存已采 RSSI 继续保留。
        if (g_points[i].rssi != POSITION_DATA_RSSI_INVALID)
            new_points[nidx].rssi = g_points[i].rssi;
    }

    free(g_points);
    g_points = new_points;
    g_point_count = new_count;
    g_point_cap = new_cap;
    pthread_mutex_unlock(&g_store_mutex);
    return POSITION_DATA_OK;
}

PositionDataResult PositionDataCheckStorageWritable(void)
{
    char probe[320];
    char replacement[328];
    char csv_path[sizeof(g_csv_file)];
    int fd = -1;
    int replacement_fd = -1;
    int ok = 0;
    static unsigned long serial = 0;

    pthread_mutex_lock(&g_store_mutex);
    if (!g_inited || !g_csv_file[0])
    {
        pthread_mutex_unlock(&g_store_mutex);
        return POSITION_DATA_NOT_INITIALIZED;
    }
    CopyText(csv_path, sizeof(csv_path), g_csv_file);
    ++serial;
    snprintf(probe, sizeof(probe), "%s.probe.%lu.%lu", csv_path, PDS_GETPID(), serial);
    snprintf(replacement, sizeof(replacement), "%s.new", probe);
    pthread_mutex_unlock(&g_store_mutex);

    fd = PDS_OPEN_EXCL(probe);
    if (fd < 0) goto done;
    replacement_fd = PDS_OPEN_EXCL(replacement);
    if (replacement_fd < 0) goto done;
    if (PDS_WRITE(fd, "probe\n", 6) != 6 || PDS_FSYNC(fd) != 0) goto done;
    if (PDS_WRITE(replacement_fd, "probe\n", 6) != 6 || PDS_FSYNC(replacement_fd) != 0) goto done;
    ok = (PDS_CLOSE(fd) == 0);
    fd = -1;
    if (PDS_CLOSE(replacement_fd) != 0) ok = 0;
    replacement_fd = -1;
    if (ok) ok = (PdsAtomicRename(replacement, probe) == 0);
    remove(replacement);
    remove(probe);
    return ok ? POSITION_DATA_OK : POSITION_DATA_PERSISTENCE_FAILED;

done:
    if (replacement_fd >= 0) { PDS_CLOSE(replacement_fd); remove(replacement); }
    if (fd >= 0) { PDS_CLOSE(fd); remove(probe); }
    return POSITION_DATA_PERSISTENCE_FAILED;
}

const char* PositionDataResultText(PositionDataResult result)
{
    switch (result)
    {
        case POSITION_DATA_OK: return "OK";
        case POSITION_DATA_BUSY_RESERVED: return "BUSY_RESERVED";
        case POSITION_DATA_IO_RETRYABLE: return "IO_RETRYABLE";
        case POSITION_DATA_INVALID_DATA: return "INVALID_DATA";
        case POSITION_DATA_TOPOLOGY_CHANGED: return "TOPOLOGY_CHANGED";
        case POSITION_DATA_NOT_INITIALIZED: return "NOT_INITIALIZED";
        case POSITION_DATA_PERSISTENCE_FAILED: return "PERSISTENCE_FAILED";
        default: return "UNKNOWN";
    }
}
