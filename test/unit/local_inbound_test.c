#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

/* 生产代码固定使用RK3588/POSIX；宿主机测试只在这里替换文件系统调用。 */
#ifdef _WIN32
#include <io.h>
static int TestLocalInboundRename(const char* from, const char* to)
{
    remove(to);
    return rename(from, to);
}
#define LOCAL_INBOUND_RENAME(from, to) TestLocalInboundRename((from), (to))
#endif

static int g_fail_sync;
static int g_close_calls;

static int TestLocalInboundSync(int fd)
{
    if (g_fail_sync)
        return -1;
#ifdef _WIN32
    return _commit(fd);
#else
    return fsync(fd);
#endif
}

static int TestLocalInboundClose(FILE* fp)
{
    ++g_close_calls;
    return fclose(fp);
}

#define LOCAL_INBOUND_FSYNC(fd) TestLocalInboundSync(fd)
#define fclose TestLocalInboundClose
#include "../../src/shuttle_core/src/app/local_inbound.c"
#undef fclose

static int g_execute_enabled = 1;
static int g_entry_state = 0;
static int g_target5_state = 0;
static int g_target7_state = 0;
static char g_entry_pallet[64];
static char g_target5_pallet[64];
static char g_target7_pallet[64];
static int g_vehicle_ready = 1;
static int g_ready_wait_calls;
static const char* g_seed_sku_when_ready;

// 实时任务测试：在规划器运行时追加SKU，并记录调用次数或模拟执行失败。
static const char* g_append_sku_during_queue;
static int g_queue_calls;
static int g_queue_result;

int Task_IsLocalExecutionEnabled(void)
{
    return g_execute_enabled;
}

int LocalTaskPlanner_WaitUntilReady(void)
{
    ++g_ready_wait_calls;
    if (!g_vehicle_ready)
        return 0;
    if (g_seed_sku_when_ready)
    {
        FILE* fp = fopen(g_seed_sku_when_ready, "w");
        assert(fp != NULL);
        assert(fputs(SKU_HEADER "\nP001,托盘,1/1/1,入库点,0,,,\n", fp) >= 0);
        assert(fclose(fp) == 0);
        g_seed_sku_when_ready = NULL;
    }
    return 1;
}

int RecoveryPlanner_PlanToTarget(const char* csv_file,
                                 int start_x, int start_y, int start_z,
                                 int hasrack,
                                 int target_x, int target_y, int target_z,
                                 RecoveryPlanResult* out_result,
                                 char* error_text, size_t error_text_size)
{
    (void)csv_file;
    (void)start_y;
    (void)start_z;
    (void)hasrack;
    (void)target_y;
    (void)target_z;
    (void)error_text;
    (void)error_text_size;
    memset(out_result, 0, sizeof(*out_result));
    if (target_x == 1 || target_x == 5)
    {
        out_result->total_distance = abs(target_x - start_x) * 1040;
        out_result->waypoint_count = 3;
        return RECOVERY_PLAN_OK;
    }
    if (target_x == 7)
    {
        out_result->total_distance = abs(target_x - start_x) * 1040;
        out_result->waypoint_count = 2;
        return RECOVERY_PLAN_OK;
    }
    return RECOVERY_PLAN_NO_PATH;
}

void RecoveryPlanner_FreeResult(RecoveryPlanResult* result)
{
    if (result) memset(result, 0, sizeof(*result));
}

int PositionDataGetPointState(unsigned int x, unsigned int y, unsigned int z,
                              int* out_state, int* out_junction)
{
    if (y != 1 || z != 1 || !out_state)
        return 0;
    if (x == 1) *out_state = g_entry_state;
    else if (x == 5) *out_state = g_target5_state;
    else if (x == 7) *out_state = g_target7_state;
    else return 0;
    if (out_junction) *out_junction = 0;
    return 1;
}

int PositionDataGetPointLocation(unsigned int x, unsigned int y, unsigned int z,
                                 int* out_location)
{
    if (!out_location || y != 1 || z != 1)
        return 0;
    if (x == 1 || x == 5 || x == 7)
    {
        *out_location = 1;
        return 1;
    }
    if (x == 2 || x == 3 || x == 4 || x == 6)
    {
        *out_location = 0;
        return 1;
    }
    return 0;
}

int PositionDataUpdatePointState(unsigned int x, unsigned int y, unsigned int z,
                                 int expected_state, int new_state)
{
    int* state = NULL;
    if (y != 1 || z != 1)
        return 0;
    if (x == 1) state = &g_entry_state;
    else if (x == 5) state = &g_target5_state;
    else if (x == 7) state = &g_target7_state;
    if (!state || *state != expected_state)
        return 0;
    *state = new_state;
    return 1;
}

int PositionDataGetPointBinding(unsigned int x, unsigned int y, unsigned int z,
                                int* out_state, int* out_junction,
                                char* out_pallet_id, size_t pallet_id_size)
{
    if (!PositionDataGetPointState(x, y, z, out_state, out_junction) ||
        !out_pallet_id || pallet_id_size < 5)
        return 0;
    snprintf(out_pallet_id, pallet_id_size, "%s",
             x == 1 ? g_entry_pallet : x == 5 ? g_target5_pallet : g_target7_pallet);
    return 1;
}

int PositionDataUpdatePointBinding(unsigned int x, unsigned int y, unsigned int z,
                                   int expected_state, const char* expected_pallet_id,
                                   int new_state, const char* new_pallet_id)
{
    char* pallet = x == 1 ? g_entry_pallet : x == 5 ? g_target5_pallet :
                   x == 7 ? g_target7_pallet : NULL;
    if (!pallet || strcmp(pallet, expected_pallet_id) != 0 ||
        !PositionDataUpdatePointState(x, y, z, expected_state, new_state))
        return 0;
    snprintf(pallet, 64, "%s", new_pallet_id);
    return 1;
}

int LocalTaskPlanner_RunTaskOnce(const char* task_file, const char* map_file,
                                 const char* parent_task_id)
{
    BusinessTaskTable table;
    size_t index;
    (void)map_file;
    assert(parent_task_id && *parent_task_id);
    ++g_queue_calls;
    if (g_append_sku_during_queue)
    {
        FILE* fp = fopen(g_append_sku_during_queue, "a");
        assert(fp != NULL);
        assert(fputs("P002,托盘,1/1/1,入库点,0,,,\n", fp) >= 0);
        assert(fclose(fp) == 0);
        g_append_sku_during_queue = NULL;
    }
    if (g_queue_result != 0)
        return g_queue_result;
    if (!g_execute_enabled)
        return 0;
    assert(ReadBusinessTasks(task_file, &table));
    for (index = 0; index < table.count; ++index)
    {
        InboundPoint target;
        if (strcmp(table.rows[index].parent_task_id, parent_task_id) != 0 ||
            strcmp(table.rows[index].status, TASK_COMPLETED) == 0)
            continue;
        CopyText(table.rows[index].status, sizeof(table.rows[index].status),
                 TASK_COMPLETED);
        if (table.rows[index].sequence_no == 3 &&
            ParsePoint(table.rows[index].target_point, &target))
        {
            InboundPoint pickup;
            assert(ParsePoint(table.rows[index].start_point, &pickup));
            assert(PositionDataUpdatePointBinding((unsigned int)pickup.x,
                                                  (unsigned int)pickup.y,
                                                  (unsigned int)pickup.z, 2,
                                                  table.rows[index].pallet_id, 0, ""));
            assert(PositionDataUpdatePointBinding((unsigned int)target.x,
                                                  (unsigned int)target.y,
                                                  (unsigned int)target.z, 0, "", 2,
                                                  table.rows[index].pallet_id));
        }
    }
    assert(WriteBusinessTasks(task_file, &table));
    return 0;
}

void LocalTaskPlanner_GetExceptionSnapshot(LocalTaskExceptionSnapshot* snapshot)
{
    memset(snapshot, 0, sizeof(*snapshot));
    snapshot->phase = LOCAL_TASK_BUSINESS_MOVE_TO_PICKUP;
}

static void WriteTextFile(const char* path, const char* text)
{
    FILE* fp = fopen(path, "w");
    assert(fp != NULL);
    assert(fputs(text, fp) >= 0);
    assert(fclose(fp) == 0);
}

static void ResetFiles(const char* prefix, int with_sku)
{
    char path[256];
    snprintf(path, sizeof(path), "%s_map.csv", prefix);
    WriteTextFile(path,
        "xyz,distance_x,distance_y,state,junction,RSSI,pallet_id,location\n"
        "1/1/1,0,0,0,0,-50,,1\n"
        "2/1/1,1040,0,0,1,-50,,0\n"
        "3/1/1,2080,0,0,0,-50,,0\n"
        "4/1/1,3120,0,0,1,-50,,0\n"
        "5/1/1,4160,0,0,0,-50,,1\n"
        "6/1/1,5200,0,0,1,-50,,0\n"
        "7/1/1,6240,0,0,0,-50,,1\n");
    snprintf(path, sizeof(path), "%s_sku.csv", prefix);
    WriteTextFile(path, with_sku ?
        SKU_HEADER "\nP001,托盘,1/1/1,入库点,0,,,\n" :
        SKU_HEADER "\n");
    snprintf(path, sizeof(path), "%s_business.csv", prefix);
    WriteTextFile(path, BUSINESS_TASK_HEADER "\n");
    g_entry_state = 0;
    g_target5_state = 0;
    g_target7_state = 0;
    g_entry_pallet[0] = g_target5_pallet[0] = g_target7_pallet[0] = '\0';
    g_vehicle_ready = 1;
    g_ready_wait_calls = 0;
    g_seed_sku_when_ready = NULL;
    g_append_sku_during_queue = NULL;
    g_queue_calls = 0;
    g_queue_result = 0;
}

/* 两个托盘全部入库后，再清空已存储托盘的终点发起实时出库。 */
static void TestLiveInboundThenOutbound(void)
{
    const char* prefix = "build/test/local_inbound_live_append";
    char sku_path[256], business_path[256], map_path[256];
    SkuTable sku;
    BusinessTaskTable tasks;
    char error[128] = {0};
    int found_p001 = 0;
    int found_p002 = 0;
    size_t p001_index;

    ResetFiles(prefix, 1);
    snprintf(sku_path, sizeof(sku_path), "%s_sku.csv", prefix);
    snprintf(business_path, sizeof(business_path), "%s_business.csv", prefix);
    snprintf(map_path, sizeof(map_path), "%s_map.csv", prefix);
    g_execute_enabled = 1;
    g_append_sku_during_queue = sku_path;

    // Step 1：P001执行期间加入P002，等待两个入库任务全部完成。
    assert(LocalInbound_RunPendingOnce(sku_path, business_path, map_path) == 0);
    assert(ReadSkuTable(sku_path, &sku, error, sizeof(error)));
    assert(sku.count == 2);
    for (size_t index = 0; index < sku.count; ++index)
    {
        if (strcmp(sku.rows[index].pallet_id, "P001") == 0)
            found_p001 = strcmp(sku.rows[index].status, SKU_STORED) == 0;
        if (strcmp(sku.rows[index].pallet_id, "P002") == 0)
            found_p002 = strcmp(sku.rows[index].status, SKU_STORED) == 0;
    }
    assert(found_p001 && found_p002);  // 两个托盘必须先全部完成入库
    assert(g_queue_calls == 2);

    // Step 2：两个托盘都已存储后，清空P001终点来发起出库。
    for (p001_index = 0; p001_index < sku.count; ++p001_index)
        if (strcmp(sku.rows[p001_index].pallet_id, "P001") == 0)
            break;
    assert(p001_index < sku.count);
    sku.rows[p001_index].target_point[0] = '\0';
    assert(WriteSkuTable(sku_path, &sku));
    assert(LocalInbound_RunPendingOnce(sku_path, business_path, map_path) == 0);

    // Step 3：核对P001已出库、P002仍存储，三组四阶段任务全部完成。
    assert(ReadSkuTable(sku_path, &sku, error, sizeof(error)));
    assert(sku.count == 1);
    assert(strcmp(sku.rows[0].pallet_id, "P002") == 0);
    assert(strcmp(sku.rows[0].status, SKU_STORED) == 0);
    assert(g_queue_calls == 3);
    assert(g_entry_state == 2 && strcmp(g_entry_pallet, "P001") == 0);
    assert(g_target5_state == 0 && !g_target5_pallet[0]);
    assert(g_target7_state == 2 && strcmp(g_target7_pallet, "P002") == 0);
    assert(ReadBusinessTasks(business_path, &tasks));
    assert(tasks.count == 12);
    for (size_t index = 0; index < tasks.count; ++index)
        assert(strcmp(tasks.rows[index].status, TASK_COMPLETED) == 0);
}

/* 当前任务失败后保留新SKU，但不能越过失败记录继续执行。 */
static void TestFailedTaskBlocksFollowingSku(void)
{
    const char* prefix = "build/test/local_inbound_live_failure";
    char sku_path[256], business_path[256], map_path[256];
    SkuTable sku;
    char error[128] = {0};
    int found_failed = 0;
    int found_pending = 0;

    ResetFiles(prefix, 1);
    snprintf(sku_path, sizeof(sku_path), "%s_sku.csv", prefix);
    snprintf(business_path, sizeof(business_path), "%s_business.csv", prefix);
    snprintf(map_path, sizeof(map_path), "%s_map.csv", prefix);
    g_execute_enabled = 1;
    g_append_sku_during_queue = sku_path;
    g_queue_result = -1;

    // Step 1：第一条任务失败时，第二条新增SKU仍须保留。
    assert(LocalInbound_RunPendingOnce(sku_path, business_path, map_path) == -1);
    assert(ReadSkuTable(sku_path, &sku, error, sizeof(error)));
    assert(sku.count == 2);
    for (size_t index = 0; index < sku.count; ++index)
    {
        if (strcmp(sku.rows[index].pallet_id, "P001") == 0)
            found_failed = strcmp(sku.rows[index].status, SKU_FAILED) == 0 &&
                           strcmp(sku.rows[index].error_code, "EXEC_FAILED") == 0;
        if (strcmp(sku.rows[index].pallet_id, "P002") == 0)
            found_pending = strcmp(sku.rows[index].status, SKU_PENDING) == 0;
    }
    assert(found_failed && found_pending);
    assert(g_queue_calls == 1);

    // Step 2：失败记录未处理前，再次扫描也不能越过它执行P002。
    assert(LocalInbound_RunPendingOnce(sku_path, business_path, map_path) == -1);
    assert(g_queue_calls == 1);
}

static void TestCompletedInbound(void)
{
    const char* prefix = "build/test/local_inbound_complete";
    char sku_path[256], business_path[256], map_path[256];
    SkuTable sku;
    BusinessTaskTable tasks;
    char error[128];
    size_t index;

    ResetFiles(prefix, 1);
    snprintf(sku_path, sizeof(sku_path), "%s_sku.csv", prefix);
    snprintf(business_path, sizeof(business_path), "%s_business.csv", prefix);
    snprintf(map_path, sizeof(map_path), "%s_map.csv", prefix);
    g_execute_enabled = 1;
    {
        int result = LocalInbound_RunPendingOnce(sku_path, business_path, map_path);
        if (result != 0) fprintf(stderr, "completed inbound result=%d\n", result);
        assert(result == 0);
    }
    assert(ReadSkuTable(sku_path, &sku, error, sizeof(error)));
    assert(sku.count == 1);
    assert(strcmp(sku.rows[0].target_point, "5/1/1") == 0);
    assert(strcmp(sku.rows[0].current_segment, "货位") == 0);
    assert(strcmp(sku.rows[0].status, SKU_STORED) == 0);
    assert(strcmp(sku.rows[0].task_id, "IN000001") == 0);
    assert(g_entry_state == 0);
    assert(g_target5_state == 2);
    assert(ReadBusinessTasks(business_path, &tasks));
    assert(tasks.count == 4);
    for (index = 0; index < tasks.count; ++index)
        assert(strcmp(tasks.rows[index].status, TASK_COMPLETED) == 0);
}

/* 同一SKU行先入库；清空已存储终点后出库，完成时删除该行。 */
static void TestCompletedOutbound(void)
{
    const char* prefix = "build/test/local_outbound_complete";
    char sku_path[256], business_path[256], map_path[256];
    SkuTable sku;
    BusinessTaskTable tasks;
    char error[128] = {0};
    size_t index;

    ResetFiles(prefix, 1);
    snprintf(sku_path, sizeof(sku_path), "%s_sku.csv", prefix);
    snprintf(business_path, sizeof(business_path), "%s_business.csv", prefix);
    snprintf(map_path, sizeof(map_path), "%s_map.csv", prefix);
    g_execute_enabled = 1;
    assert(LocalInbound_RunPendingOnce(sku_path, business_path, map_path) == 0);
    assert(ReadSkuTable(sku_path, &sku, error, sizeof(error)));
    assert(sku.count == 1 && strcmp(sku.rows[0].status, SKU_STORED) == 0);
    sku.rows[0].target_point[0] = '\0';
    assert(WriteSkuTable(sku_path, &sku));
    assert(LocalInbound_RunPendingOnce(sku_path, business_path, map_path) == 0);
    assert(ReadSkuTable(sku_path, &sku, error, sizeof(error)) && sku.count == 0);
    assert(g_target5_state == 0 && !g_target5_pallet[0]);
    assert(g_entry_state == 2 && strcmp(g_entry_pallet, "P001") == 0);
    assert(ReadBusinessTasks(business_path, &tasks));
    assert(tasks.count == 8);
    assert(strcmp(tasks.rows[6].start_point, "5/1/1") == 0);
    for (index = 4; index < tasks.count; ++index)
    {
        assert(strcmp(tasks.rows[index].task_type, "出库") == 0);
        assert(strcmp(tasks.rows[index].status, TASK_COMPLETED) == 0);
    }
    assert(LocalInbound_RunPendingOnce(sku_path, business_path, map_path) == 0);
    assert(ReadBusinessTasks(business_path, &tasks) && tasks.count == 8);

    /* 模拟四步已完成、地图已写回，但上次删除SKU文件失败。 */
    WriteTextFile(sku_path, SKU_HEADER "\n"
        "P001,托盘,5/1/1,货位,执行中,1/1/1,OUT000001,\n");
    assert(LocalInbound_RunPendingOnce(sku_path, business_path, map_path) == 0);
    assert(ReadSkuTable(sku_path, &sku, error, sizeof(error)) && sku.count == 0);
    assert(ReadBusinessTasks(business_path, &tasks) && tasks.count == 8);
}

/* 出库只规划后重新启动，沿用同一OUT号，不重复创建子任务。 */
static void TestOutboundResumesAllocation(void)
{
    const char* prefix = "build/test/local_outbound_resume";
    char sku_path[256], business_path[256], map_path[256];
    SkuTable sku;
    BusinessTaskTable tasks;
    char error[128] = {0};

    ResetFiles(prefix, 1);
    snprintf(sku_path, sizeof(sku_path), "%s_sku.csv", prefix);
    snprintf(business_path, sizeof(business_path), "%s_business.csv", prefix);
    snprintf(map_path, sizeof(map_path), "%s_map.csv", prefix);
    g_execute_enabled = 1;
    assert(LocalInbound_RunPendingOnce(sku_path, business_path, map_path) == 0);
    assert(ReadSkuTable(sku_path, &sku, error, sizeof(error)));
    sku.rows[0].target_point[0] = '\0';
    assert(WriteSkuTable(sku_path, &sku));

    g_execute_enabled = 0;
    assert(LocalInbound_RunPendingOnce(sku_path, business_path, map_path) == 0);
    assert(ReadSkuTable(sku_path, &sku, error, sizeof(error)) && sku.count == 1);
    assert(strcmp(sku.rows[0].task_id, "OUT000001") == 0);
    assert(strcmp(sku.rows[0].status, SKU_ALLOCATED) == 0);
    assert(ReadBusinessTasks(business_path, &tasks) && tasks.count == 8);
    assert(LocalInbound_RunPendingOnce(sku_path, business_path, map_path) == 0);
    assert(ReadBusinessTasks(business_path, &tasks) && tasks.count == 8);

    g_execute_enabled = 1;
    assert(LocalInbound_RunPendingOnce(sku_path, business_path, map_path) == 0);
    assert(ReadSkuTable(sku_path, &sku, error, sizeof(error)) && sku.count == 0);
    assert(ReadBusinessTasks(business_path, &tasks) && tasks.count == 8);
}

/* Linux的snprintf不能用于同一缓冲区自拷贝；通用复制函数必须安全。 */
static void TestCopyTextAllowsOverlap(void)
{
    char text[16] = "5/1/1";
    assert(CopyText(text, sizeof(text), text));
    assert(strcmp(text, "5/1/1") == 0);
    assert(CopyText(text, sizeof(text), text + 2));
    assert(strcmp(text, "1/1") == 0);
}

/* 同一托盘两行不再合法，旧AUTO出库记录也必须迁移。 */
static void TestDuplicatePalletRejected(void)
{
    const char* prefix = "build/test/local_duplicate_sku";
    char sku_path[256];
    SkuTable sku;
    char error[128] = {0};

    ResetFiles(prefix, 0);
    snprintf(sku_path, sizeof(sku_path), "%s_sku.csv", prefix);
    WriteTextFile(sku_path, SKU_HEADER "\n"
        "P105,托盘,1/1/1,入库点,0,,,\n"
        "P105,托盘,5/1/1,入库点,0,,,\n");
    assert(!ReadSkuTable(sku_path, &sku, error, sizeof(error)));
    WriteTextFile(sku_path, SKU_HEADER "\nP105,托盘,AUTO,货位,0,,,\n");
    assert(!ReadSkuTable(sku_path, &sku, error, sizeof(error)));
}

/* 只有完成的入库任务才能作为清空终点后的出库取货点。 */
static void TestOutboundRequiresCompletedInbound(void)
{
    const char* prefix = "build/test/local_outbound_requires_inbound";
    char sku_path[256], business_path[256], map_path[256];
    SkuTable sku;
    char error[128] = {0};

    ResetFiles(prefix, 0);
    snprintf(sku_path, sizeof(sku_path), "%s_sku.csv", prefix);
    snprintf(business_path, sizeof(business_path), "%s_business.csv", prefix);
    snprintf(map_path, sizeof(map_path), "%s_map.csv", prefix);
    WriteTextFile(sku_path, SKU_HEADER "\n"
        "P105,托盘,1/1/1,货位,已存储,,IN000001,\n");
    g_execute_enabled = 1;
    assert(LocalInbound_RunPendingOnce(sku_path, business_path, map_path) == -1);
    assert(ReadSkuTable(sku_path, &sku, error, sizeof(error)));
    assert(sku.count == 1 && strcmp(sku.rows[0].status, SKU_STORED) == 0);
}

/* 出口被占或源货位绑定不一致时绝不生成子任务。 */
static void TestOutboundRejectsInvalidBindings(void)
{
    const char* prefix = "build/test/local_outbound_reject";
    char sku_path[256], business_path[256], map_path[256];
    SkuTable sku;
    BusinessTaskTable tasks;
    char error[128] = {0};

    ResetFiles(prefix, 1);
    snprintf(sku_path, sizeof(sku_path), "%s_sku.csv", prefix);
    snprintf(business_path, sizeof(business_path), "%s_business.csv", prefix);
    snprintf(map_path, sizeof(map_path), "%s_map.csv", prefix);
    g_execute_enabled = 1;
    assert(LocalInbound_RunPendingOnce(sku_path, business_path, map_path) == 0);
    assert(ReadSkuTable(sku_path, &sku, error, sizeof(error)));
    sku.rows[0].target_point[0] = '\0';
    assert(WriteSkuTable(sku_path, &sku));
    strcpy(g_target5_pallet, "OTHER");
    assert(LocalInbound_RunPendingOnce(sku_path, business_path, map_path) == -1);
    assert(ReadBusinessTasks(business_path, &tasks) && tasks.count == 4);
    strcpy(g_target5_pallet, "P001");
    g_entry_state = 2;
    strcpy(g_entry_pallet, "OTHER");
    assert(LocalInbound_RunPendingOnce(sku_path, business_path, map_path) == -1);
    assert(ReadBusinessTasks(business_path, &tasks) && tasks.count == 4);
}

static void TestPlanOnlyKeepsAllocation(void)
{
    const char* prefix = "build/test/local_inbound_plan";
    char sku_path[256], business_path[256], map_path[256];
    SkuTable sku;
    BusinessTaskTable tasks;
    char error[128];

    ResetFiles(prefix, 1);
    snprintf(sku_path, sizeof(sku_path), "%s_sku.csv", prefix);
    snprintf(business_path, sizeof(business_path), "%s_business.csv", prefix);
    snprintf(map_path, sizeof(map_path), "%s_map.csv", prefix);
    g_execute_enabled = 0;
    assert(LocalInbound_RunPendingOnce(sku_path, business_path, map_path) == 0);
    assert(ReadSkuTable(sku_path, &sku, error, sizeof(error)));
    assert(strcmp(sku.rows[0].status, SKU_ALLOCATED) == 0);
    {
        FILE* fp = fopen(sku_path, "r");
        char line[256];
        assert(fp != NULL);
        assert(fgets(line, sizeof(line), fp) != NULL);
        assert(fgets(line, sizeof(line), fp) != NULL);
        fclose(fp);
        assert(strstr(line, ",1,5/1/1,IN000001,") != NULL);
    }
    assert(strcmp(sku.rows[0].target_point, "5/1/1") == 0);
    assert(g_entry_state == 2);
    assert(g_target5_state == 0);
    assert(ReadBusinessTasks(business_path, &tasks));
    assert(tasks.count == 4);
    assert(strcmp(tasks.rows[0].status, TASK_PENDING) == 0);

    /* 重启后从已分配状态继续，不重复生成主任务或四个子任务。 */
    g_execute_enabled = 1;
    assert(LocalInbound_RunPendingOnce(sku_path, business_path, map_path) == 0);
    assert(ReadSkuTable(sku_path, &sku, error, sizeof(error)));
    assert(strcmp(sku.rows[0].status, SKU_STORED) == 0);
    assert(ReadBusinessTasks(business_path, &tasks));
    assert(tasks.count == 4);

    /* 已完成任务可重复扫描，三张表保持不变。 */
    assert(LocalInbound_RunPendingOnce(sku_path, business_path, map_path) == 0);
    assert(ReadBusinessTasks(business_path, &tasks));
    assert(tasks.count == 4);
}

/* SKU指定7/1/1时，取货、选位和完成校验都不能回退到旧的1/1/1。 */
static void TestSkuSpecifiedPickupPoint(void)
{
    const char* prefix = "build/test/local_inbound_variable_start";
    char sku_path[256], business_path[256], map_path[256];
    SkuTable sku;
    BusinessTaskTable tasks;
    char error[128] = {0};

    ResetFiles(prefix, 0);
    snprintf(sku_path, sizeof(sku_path), "%s_sku.csv", prefix);
    snprintf(business_path, sizeof(business_path), "%s_business.csv", prefix);
    snprintf(map_path, sizeof(map_path), "%s_map.csv", prefix);
    WriteTextFile(sku_path, SKU_HEADER "\nP009,托盘,7/1/1,入库点,0,,,\n");
    g_execute_enabled = 1;
    assert(LocalInbound_RunPendingOnce(sku_path, business_path, map_path) == 0);
    assert(ReadSkuTable(sku_path, &sku, error, sizeof(error)));
    assert(strcmp(sku.rows[0].start_point, "7/1/1") == 0);
    assert(strcmp(sku.rows[0].target_point, "5/1/1") == 0);
    assert(strcmp(sku.rows[0].status, SKU_STORED) == 0);
    assert(g_entry_state == 0 && g_target7_state == 0 && g_target5_state == 2);
    assert(strcmp(g_target5_pallet, "P009") == 0);
    assert(ReadBusinessTasks(business_path, &tasks));
    assert(tasks.count == 4);
    assert(strcmp(tasks.rows[0].target_point, "7/1/1") == 0);
    assert(strcmp(tasks.rows[1].start_point, "7/1/1") == 0);
    assert(strcmp(tasks.rows[2].start_point, "7/1/1") == 0);
}

/* 坐标格式虽合法，但地图里没有该点时不能生成任务或写成已分配。 */
static void TestMissingSkuPickupPoint(void)
{
    const char* prefix = "build/test/local_inbound_missing_start";
    char sku_path[256], business_path[256], map_path[256];
    SkuTable sku;
    BusinessTaskTable tasks;
    char error[128] = {0};

    ResetFiles(prefix, 0);
    snprintf(sku_path, sizeof(sku_path), "%s_sku.csv", prefix);
    snprintf(business_path, sizeof(business_path), "%s_business.csv", prefix);
    snprintf(map_path, sizeof(map_path), "%s_map.csv", prefix);
    WriteTextFile(sku_path, SKU_HEADER "\nP009,托盘,9/1/1,入库点,0,,,\n");
    g_execute_enabled = 1;
    assert(LocalInbound_RunPendingOnce(sku_path, business_path, map_path) == -1);
    assert(ReadSkuTable(sku_path, &sku, error, sizeof(error)));
    assert(strcmp(sku.rows[0].status, SKU_PENDING) == 0);
    assert(!sku.rows[0].target_point[0] && !sku.rows[0].task_id[0]);
    assert(ReadBusinessTasks(business_path, &tasks));
    assert(tasks.count == 0);
}

/* 自动就绪前不碰SKU；就绪时重新读取刚写入的记录。 */
static void TestReadSkuAfterVehicleReady(void)
{
    const char* prefix = "build/test/local_inbound_ready_order";
    char sku_path[256], business_path[256], map_path[256];
    SkuTable sku;
    char error[128] = {0};

    ResetFiles(prefix, 0);
    snprintf(sku_path, sizeof(sku_path), "%s_sku.csv", prefix);
    snprintf(business_path, sizeof(business_path), "%s_business.csv", prefix);
    snprintf(map_path, sizeof(map_path), "%s_map.csv", prefix);
    g_execute_enabled = 1;
    g_vehicle_ready = 0;
    assert(LocalInbound_RunPendingOnce(sku_path, business_path, map_path) == -1);
    assert(g_ready_wait_calls == 1);
    assert(ReadSkuTable(sku_path, &sku, error, sizeof(error)));
    assert(sku.count == 0);

    g_vehicle_ready = 1;
    g_seed_sku_when_ready = sku_path;
    assert(LocalInbound_RunPendingOnce(sku_path, business_path, map_path) == 0);
    assert(g_ready_wait_calls >= 3);
    assert(ReadSkuTable(sku_path, &sku, error, sizeof(error)));
    assert(sku.count == 1 && strcmp(sku.rows[0].status, SKU_STORED) == 0);
}

static void TestSkuNumericAndChineseStatuses(void)
{
    const char* path = "build/test/local_inbound_status_sku.csv";
    SkuTable sku;
    char error[128] = {0};

    // 0/1和既有中文写法都能读入，并统一转换为内部0/1。
    WriteTextFile(path, SKU_HEADER "\n"
        "P001,托盘,1/1/1,入库点,0,,,\n"
        "P002,托盘,1/1/1,入库点,1,5/1/1,IN000002,\n"
        "P003,托盘,1/1/1,入库点,未分配,,,\n"
        "P004,托盘,1/1/1,入库点,已分配,7/1/1,IN000004,\n"
        "P005,托盘,1/1/1,入库点,待分配,,,\n");
    assert(ReadSkuTable(path, &sku, error, sizeof(error)));
    assert(sku.count == 5);
    assert(strcmp(sku.rows[0].status, SKU_PENDING) == 0);
    assert(strcmp(sku.rows[1].status, SKU_ALLOCATED) == 0);
    assert(strcmp(sku.rows[2].status, SKU_PENDING) == 0);
    assert(strcmp(sku.rows[3].status, SKU_ALLOCATED) == 0);
    assert(strcmp(sku.rows[4].status, SKU_PENDING) == 0);
    assert(WriteSkuTable(path, &sku));
    {
        FILE* fp = fopen(path, "r");
        char line[256];
        assert(fp != NULL);
        assert(fgets(line, sizeof(line), fp) != NULL);
        for (size_t index = 0; index < 5; ++index)
        {
            assert(fgets(line, sizeof(line), fp) != NULL);
            assert(strstr(line, index == 1 || index == 3 ?
                          ",IN0000" : ",0,,,") != NULL);
        }
        fclose(fp);
    }
    assert(ReadSkuTable(path, &sku, error, sizeof(error)));
    assert(strcmp(sku.rows[2].status, "0") == 0);
    assert(strcmp(sku.rows[3].status, "1") == 0);

    /* 人工表单可省略末尾两个空列，读取后补为空值。 */
    WriteTextFile(path, SKU_HEADER "\nP104,托盘,1/2/1,入库点,0,\n");
    assert(ReadSkuTable(path, &sku, error, sizeof(error)));
    assert(sku.count == 1 && !sku.rows[0].task_id[0] && !sku.rows[0].error_code[0]);

    WriteTextFile(path, SKU_HEADER "\nP001,托盘,1/1/1,入库点,2,,,\n");
    assert(!ReadSkuTable(path, &sku, error, sizeof(error)));
    remove(path);
}

/* 刷盘失败仍须关闭临时文件并保留正式表，下一次正常保存可以重试。 */
static void TestSyncFailureClosesFiles(void)
{
    const char* sku_path = "build/test/local_sync_failure_sku.csv";
    const char* task_path = "build/test/local_sync_failure_business.csv";
    SkuTable sku;
    BusinessTaskTable tasks;
    char error[128] = {0};

    ResetFiles("build/test/local_sync_failure", 1);
    g_execute_enabled = 0;
    assert(LocalInbound_RunPendingOnce(sku_path, task_path,
                                      "build/test/local_sync_failure_map.csv") == 0);
    assert(ReadSkuTable(sku_path, &sku, error, sizeof(error)));
    assert(ReadBusinessTasks(task_path, &tasks));
    strcpy(sku.rows[0].cargo_type, "changed");
    strcpy(tasks.rows[0].error_code, "changed");

    g_fail_sync = 1;
    g_close_calls = 0;
    assert(!WriteSkuTable(sku_path, &sku));
    assert(g_close_calls == 1);
    assert(fopen("build/test/local_sync_failure_sku.csv.tmp", "r") == NULL);
    g_close_calls = 0;
    assert(!WriteBusinessTasks(task_path, &tasks));
    assert(g_close_calls == 1);
    assert(fopen("build/test/local_sync_failure_business.csv.tmp", "r") == NULL);
    g_fail_sync = 0;

    assert(ReadSkuTable(sku_path, &sku, error, sizeof(error)));
    assert(strcmp(sku.rows[0].cargo_type, "托盘") == 0);
    assert(ReadBusinessTasks(task_path, &tasks));
    assert(tasks.rows[0].error_code[0] == '\0');
    assert(WriteSkuTable(sku_path, &sku));
    assert(WriteBusinessTasks(task_path, &tasks));
    g_execute_enabled = 1;
}

int main(void)
{
    TestSyncFailureClosesFiles();
    TestCopyTextAllowsOverlap();
    TestSkuNumericAndChineseStatuses();
    TestCompletedInbound();
    TestLiveInboundThenOutbound();
    TestFailedTaskBlocksFollowingSku();
    TestCompletedOutbound();
    TestOutboundResumesAllocation();
    TestDuplicatePalletRejected();
    TestOutboundRequiresCompletedInbound();
    TestOutboundRejectsInvalidBindings();
    TestPlanOnlyKeepsAllocation();
    TestSkuSpecifiedPickupPoint();
    TestMissingSkuPickupPoint();
    TestReadSkuAfterVehicleReady();
    puts("local_inbound_test: PASS");
    return 0;
}
