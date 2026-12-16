#include "rssi_collector.h"

#include <ctype.h>
#include <errno.h>
#include <limits.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include <net-snmp/net-snmp-config.h>
#include <net-snmp/net-snmp-includes.h>

#include "local_task_config.h"
#include "position_data_store.h"
#include "../common/log.h"

// 模块职责（与 position_data_store 协作）：
// 1. 解析 config/rssi.conf，并将 MySQL 连接与 SNMP 信号采集解耦：
//    - 填了数据库信息即可驱动 position_data_store 进行启动同步、周期刷新与本地写回；
//    - 同时填了 SNMP 信息且 enabled=1 时启用停车到位后的异步 RSSI 采集。
// 2. 不直接读写 position_data.csv，所有写盘均经 position_data_store 统一原子执行，
//    确保 RSSI 采样绝不覆盖本地任务提交的 state 与 pallet_id。
#define DB_TABLE_TOKEN "{db_table}"

typedef struct
{
    int enabled;
    int db_port;
    int snmp_timeout_ms;
    int state_refresh_interval_sec;
    int signal_min;
    int signal_max;
    char db_host[128];
    char db_user[128];
    char db_password[256];
    char db_name[128];
    char db_table[128];
    char point_query[2048];
    char snmp_host[128];
    char snmp_community[128];
    char snmp_oid[256];
    char signal_unit[32];
} RssiConfig;

static RssiConfig g_config;
static int g_db_enabled = 0;
static int g_snmp_enabled = 0;

static pthread_t g_worker;
static pthread_mutex_t g_request_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_request_cond = PTHREAD_COND_INITIALIZER;
static int g_started = 0;
static int g_stopping = 0;
static int g_pending = 0;
static unsigned long long g_generation = 0;
static unsigned int g_pending_x = 0;
static unsigned int g_pending_y = 0;
static unsigned int g_pending_z = 0;

static int ParseConfigInt(const char* value, int* out)
{
    char* end = NULL;
    long parsed;

    if (!value || !*value || !out)
        return 0;

    errno = 0;
    parsed = strtol(value, &end, 10);
    if (end == value || *end != '\0' || errno == ERANGE ||
        parsed < INT_MIN || parsed > INT_MAX)
        return 0;

    *out = (int)parsed;
    return 1;
}

static char* TrimConfigValue(char* text)
{
    char* end;
    while (isspace((unsigned char)*text)) text++;
    end = text + strlen(text);
    while (end > text && isspace((unsigned char)end[-1])) *--end = '\0';
    return text;
}

// 解析 config/rssi.conf，兼容原有 16 项键名，并解耦 DB 与 SNMP 开关。
static int LoadConfig(void)
{
    FILE* fp;
    char line[4096];
    unsigned int line_no = 0;
    size_t i;
    int has_db_fields;
    int has_snmp_fields;
    struct { const char* name; char* value; size_t capacity; } strings[] = {
        {"db_host", g_config.db_host, sizeof(g_config.db_host)},
        {"db_user", g_config.db_user, sizeof(g_config.db_user)},
        {"db_password", g_config.db_password, sizeof(g_config.db_password)},
        {"db_name", g_config.db_name, sizeof(g_config.db_name)},
        {"db_table", g_config.db_table, sizeof(g_config.db_table)},
        {"point_query", g_config.point_query, sizeof(g_config.point_query)},
        {"snmp_host", g_config.snmp_host, sizeof(g_config.snmp_host)},
        {"snmp_community", g_config.snmp_community, sizeof(g_config.snmp_community)},
        {"snmp_oid", g_config.snmp_oid, sizeof(g_config.snmp_oid)},
        {"signal_unit", g_config.signal_unit, sizeof(g_config.signal_unit)}
    };
    struct { const char* name; int* value; } numbers[] = {
        {"enabled", &g_config.enabled}, {"db_port", &g_config.db_port},
        {"snmp_timeout_ms", &g_config.snmp_timeout_ms},
        {"state_refresh_interval_sec", &g_config.state_refresh_interval_sec},
        {"signal_min", &g_config.signal_min}, {"signal_max", &g_config.signal_max}
    };

    memset(&g_config, 0, sizeof(g_config));
    g_db_enabled = 0;
    g_snmp_enabled = 0;
    g_config.db_port = 3306;
    g_config.snmp_timeout_ms = 500;
    g_config.state_refresh_interval_sec = 10;
    g_config.signal_min = -90;
    g_config.signal_max = -50;
    strcpy(g_config.snmp_community, "public");

    fp = fopen(RSSI_CONFIG_FILE, "r");
    if (!fp)
    {
        if (errno != ENOENT)
        {
            LOG_ERROR("读取 %s 失败: %s", RSSI_CONFIG_FILE, strerror(errno));
            return 0;
        }
        LOG_INFO("未配置 %s，信号采集与数据库同步关闭（将仅使用本地 CSV）", RSSI_CONFIG_FILE);
        return 1;
    }

    while (fgets(line, sizeof(line), fp))
    {
        char* key;
        char* value;
        int found = 0;
        line_no++;
        if (!strchr(line, '\n') && !feof(fp)) goto invalid;
        if (line_no == 1 && (unsigned char)line[0] == 0xEF &&
            (unsigned char)line[1] == 0xBB && (unsigned char)line[2] == 0xBF)
            memmove(line, line + 3, strlen(line + 3) + 1);
        key = TrimConfigValue(line);
        if (!*key || *key == '#') continue;
        value = strchr(key, '=');
        if (!value) goto invalid;
        *value++ = '\0';
        key = TrimConfigValue(key);
        value = TrimConfigValue(value);
        for (i = 0; i < sizeof(strings) / sizeof(strings[0]); i++)
        {
            if (strcmp(key, strings[i].name) != 0) continue;
            if (strlen(value) >= strings[i].capacity) goto invalid;
            strcpy(strings[i].value, value);
            found = 1;
            break;
        }
        for (i = 0; !found && i < sizeof(numbers) / sizeof(numbers[0]); i++)
        {
            if (strcmp(key, numbers[i].name) != 0) continue;
            if (!ParseConfigInt(value, numbers[i].value)) goto invalid;
            found = 1;
        }
        if (!found) goto invalid;
    }
    if (ferror(fp)) goto invalid;
    fclose(fp);

    if ((g_config.enabled != 0 && g_config.enabled != 1) ||
        g_config.db_port < 1 || g_config.db_port > 65535 ||
        g_config.snmp_timeout_ms < 1 || g_config.snmp_timeout_ms > 10000 ||
        g_config.state_refresh_interval_sec < 0 ||
        g_config.signal_min >= g_config.signal_max)
    {
        LOG_ERROR("RSSI 配置数值无效");
        return 0;
    }

    has_db_fields = *g_config.db_host && *g_config.db_user &&
                    *g_config.db_name && *g_config.db_table &&
                    *g_config.point_query;
    has_snmp_fields = *g_config.snmp_host && *g_config.snmp_oid;

    // 当前纯本地模式暂不连接 MySQL，忽略 rssi.conf 中的 db_* 配置；后续兼容 PES 时恢复：
    //    if (has_db_fields)
    //    {
    //        const char* marker = strstr(g_config.point_query, DB_TABLE_TOKEN);
    //        if (!marker || strstr(marker + sizeof(DB_TABLE_TOKEN) - 1, DB_TABLE_TOKEN))
    //        {
    //            LOG_ERROR("point_query 必须包含一次 {db_table} 表名占位符");
    //            return 0;
    //        }
    //        g_db_enabled = 1;
    //    }
    (void)has_db_fields;
    g_db_enabled = 0;

    if (g_config.enabled && has_snmp_fields)
    {
        g_snmp_enabled = 1;
    }
    else if (g_config.enabled && !has_snmp_fields)
    {
        LOG_INFO("rssi.conf 未配置 snmp_host/snmp_oid，仅停用信号采样，数据库同步不受影响");
    }

    return 1;

invalid:
    LOG_ERROR("RSSI 配置第 %u 行无效（检查键名、数值或长度）", line_no);
    fclose(fp);
    return 0;
}

// 通过 SNMP 从 AP 读取当前 RSSI。
static int SnmpReadRssi(const char* ip)
{
    netsnmp_session session;
    netsnmp_session* ss;
    netsnmp_pdu* pdu;
    netsnmp_pdu* response = NULL;
    oid anOID[MAX_OID_LEN];
    size_t anOID_len = MAX_OID_LEN;
    char* peername;
    int status;
    int rssi = RSSI_INVALID;

    if (!ip || !*ip)
        return RSSI_INVALID;

    snmp_sess_init(&session);
    peername = strdup(ip);
    if (!peername)
        return RSSI_INVALID;

    session.peername = peername;
    session.version = SNMP_VERSION_2c;
    session.community = (u_char*)g_config.snmp_community;
    session.community_len = strlen((char*)session.community);
    session.timeout = (long)g_config.snmp_timeout_ms * 1000;
    session.retries = 0;

    ss = snmp_open(&session);
    if (!ss)
    {
        free(peername);
        return RSSI_INVALID;
    }

    if (!read_objid(g_config.snmp_oid, anOID, &anOID_len))
    {
        snmp_close(ss);
        free(peername);
        return RSSI_INVALID;
    }

    pdu = snmp_pdu_create(SNMP_MSG_GET);
    snmp_add_null_var(pdu, anOID, anOID_len);
    status = snmp_synch_response(ss, pdu, &response);
    if (status == STAT_SUCCESS && response && response->errstat == SNMP_ERR_NOERROR)
    {
        netsnmp_variable_list* vars = response->variables;
        if (vars && vars->type == ASN_INTEGER)
            rssi = (int)*(vars->val.integer);
    }

    if (response)
        snmp_free_pdu(response);
    snmp_close(ss);
    free(peername);
    return rssi;
}

static void* RssiWorker(void* unused)
{
    struct timespec next_refresh;
    int refresh_enabled = 0; // 纯本地模式不定时刷库；恢复 DB 时改回 g_db_enabled && (g_config.state_refresh_interval_sec > 0)
    (void)unused;

    // 启动初始化：纯本地模式直接加载本地 position_data.csv（不连 MySQL）。
    // 后续兼容 PES/MySQL 时恢复：PositionDataInitOrSync(RSSI_DATA_FILE);
    PositionDataInitFromCsv(RSSI_DATA_FILE);

    LOG_INFO("[rssi_collector] 后台已就绪: db_enabled=%d, snmp_enabled=%d, refresh_sec=%d",
             g_db_enabled, g_snmp_enabled,
             refresh_enabled ? g_config.state_refresh_interval_sec : 0);

    if (refresh_enabled)
    {
        clock_gettime(CLOCK_REALTIME, &next_refresh);
        next_refresh.tv_sec += g_config.state_refresh_interval_sec;
    }

    for (;;)
    {
        unsigned long long generation;
        unsigned int x = 0, y = 0, z = 0;
        int rssi;
        int valid;

        pthread_mutex_lock(&g_request_lock);
        while (!g_stopping && !g_pending)
        {
            if (refresh_enabled)
            {
                if (pthread_cond_timedwait(&g_request_cond, &g_request_lock,
                                           &next_refresh) == ETIMEDOUT)
                    break;
            }
            else
            {
                pthread_cond_wait(&g_request_cond, &g_request_lock);
            }
        }
        if (g_stopping)
        {
            pthread_mutex_unlock(&g_request_lock);
            break;
        }
        if (!g_pending)
        {
            pthread_mutex_unlock(&g_request_lock);
            // 当前纯本地模式暂不执行定时刷库，后续兼容 PES 时恢复：
            //            if (g_db_enabled)
            //            {
            //                if (!PositionDataIsInitialized())
            //                    PositionDataInitOrSync(RSSI_DATA_FILE);
            //                else
            //                    PositionDataSyncFromDb(1);
            //            }
            if (refresh_enabled)
            {
                clock_gettime(CLOCK_REALTIME, &next_refresh);
                next_refresh.tv_sec += g_config.state_refresh_interval_sec;
            }
            continue;
        }

        generation = g_generation;
        x = g_pending_x;
        y = g_pending_y;
        z = g_pending_z;
        g_pending = 0;
        pthread_mutex_unlock(&g_request_lock);

        if (!g_snmp_enabled)
            continue;
        if (!PositionDataHasPoint(x, y, z))
        {
            LOG_WARN("RSSI 到位点不在点位表中: %u/%u/%u", x, y, z);
            continue;
        }

        pthread_mutex_lock(&g_request_lock);
        valid = !g_stopping && generation == g_generation;
        pthread_mutex_unlock(&g_request_lock);
        if (!valid)
            continue;

        rssi = SnmpReadRssi(g_config.snmp_host);

        pthread_mutex_lock(&g_request_lock);
        valid = !g_stopping && generation == g_generation;
        pthread_mutex_unlock(&g_request_lock);
        if (!valid)
        {
            LOG_DEBUG("RSSI 点位已离开或坐标已变更，丢弃读数: %u/%u/%u", x, y, z);
            continue;
        }
        if (rssi == RSSI_INVALID)
        {
            LOG_WARN("RSSI 读取失败或非整数，保留上次成功值: %u/%u/%u", x, y, z);
            continue;
        }

        if (PositionDataUpdateRssi(x, y, z, rssi))
            LOG_INFO("RSSI 点位 %u/%u/%u 采集成功，原始值=%d", x, y, z, rssi);
        else
            LOG_ERROR("RSSI 点位文件写入失败，保留原文件");
    }

    return NULL;
}

int RssiStart(void)
{
    int ret;

    if (!LoadConfig())
    {
        PositionDataConfigureDb(NULL);
        PositionDataInitFromCsv(RSSI_DATA_FILE);
        return 0;
    }

    // 当前纯本地模式暂不配置 MySQL 连接，只使用本地 position_data.csv；后续兼容 PES 时恢复：
    //    PositionDataDbConfig db_cfg;
    //    memset(&db_cfg, 0, sizeof(db_cfg));
    //    if (g_db_enabled)
    //    {
    //        db_cfg.enabled = 1;
    //        db_cfg.write_enabled = LocalTaskConfig_IsDbSyncWriteEnabled();
    //        db_cfg.db_port = g_config.db_port;
    //        snprintf(db_cfg.db_host, sizeof(db_cfg.db_host), "%s", g_config.db_host);
    //        snprintf(db_cfg.db_user, sizeof(db_cfg.db_user), "%s", g_config.db_user);
    //        snprintf(db_cfg.db_password, sizeof(db_cfg.db_password), "%s", g_config.db_password);
    //        snprintf(db_cfg.db_name, sizeof(db_cfg.db_name), "%s", g_config.db_name);
    //        snprintf(db_cfg.db_table, sizeof(db_cfg.db_table), "%s", g_config.db_table);
    //        snprintf(db_cfg.point_query, sizeof(db_cfg.point_query), "%s", g_config.point_query);
    //        PositionDataConfigureDb(&db_cfg);
    //    }
    //    else
    //    {
    //        PositionDataConfigureDb(NULL);
    //    }
    PositionDataConfigureDb(NULL);

    if (!g_db_enabled && !g_snmp_enabled)
    {
        // 无 DB 且无 SNMP 时，直接尝试加载本地 CSV（不存在则静默）而不必起后台线程。
        PositionDataInitFromCsv(RSSI_DATA_FILE);
        LOG_INFO("RSSI 与数据库同步均未启用，保持纯本地模式");
        return 1;
    }

    pthread_mutex_lock(&g_request_lock);
    g_stopping = 0;
    g_pending = 0;
    ret = pthread_create(&g_worker, NULL, RssiWorker, NULL);
    g_started = (ret == 0);
    pthread_mutex_unlock(&g_request_lock);
    if (ret != 0)
        LOG_ERROR("RSSI 后台线程创建失败: %s", strerror(ret));
    return ret == 0;
}

void RssiRequestSample(unsigned int x, unsigned int y, unsigned int z)
{
    pthread_mutex_lock(&g_request_lock);
    if (g_started && !g_stopping && g_snmp_enabled)
    {
        g_pending_x = x;
        g_pending_y = y;
        g_pending_z = z;
        g_generation++;
        g_pending = 1;
        pthread_cond_signal(&g_request_cond);
    }
    pthread_mutex_unlock(&g_request_lock);
}

void RssiCancelSample(void)
{
    pthread_mutex_lock(&g_request_lock);
    g_generation++;
    g_pending = 0;
    pthread_mutex_unlock(&g_request_lock);
}

void RssiClose(void)
{
    pthread_mutex_lock(&g_request_lock);
    if (!g_started)
    {
        pthread_mutex_unlock(&g_request_lock);
        return;
    }
    g_stopping = 1;
    g_generation++;
    g_pending = 0;
    pthread_cond_signal(&g_request_cond);
    pthread_mutex_unlock(&g_request_lock);
    pthread_join(g_worker, NULL);
    g_started = 0;
}
