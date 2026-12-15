#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../../src/shuttle_core/src/app/distance_calculator.h"
#include "../../src/shuttle_core/src/app/local_inbound.h"
#include "../../src/shuttle_core/src/app/local_storage_policy.h"
#include "../../src/shuttle_core/src/app/local_task_config.h"
#include "../../src/shuttle_core/src/app/position_data_store.h"
#include "../../src/shuttle_core/src/app/recovery_planner.h"
#include "../../src/shuttle_core/src/common/fleet_state_reporter.h"

/* 仅用于链接 local_inbound.c 中的接口桩 */
int Task_IsLocalExecutionEnabled(void) { return LocalTaskConfig_IsExecutionEnabled(); }
int LocalTaskPlanner_WaitUntilReady(void) { return 1; }
int LocalTaskPlanner_RunTaskOnce(const char* task_file, const char* map_file, const char* parent_task_id)
{
    (void)task_file; (void)map_file; (void)parent_task_id;
    return 0;
}

static void WriteTextFile(const char* path, const char* content)
{
    FILE* fp = fopen(path, "wb");
    assert(fp != NULL);
    assert(fwrite(content, 1, strlen(content), fp) == strlen(content));
    assert(fclose(fp) == 0);
}

static void TestLocalTaskConfigAndMultiLayerHandover(void)
{
    const char* cfg_path = "build/test/test_local_task.conf";
    int hx = 0, hy = 0;

    /* 1. 缺省配置（文件不存在）：默认仅固定交接点 1/1/1；禁放点改由数据库 location=0 控制 */
    remove(cfg_path);
    assert(LocalTaskConfig_Load(cfg_path) == 1);
    assert(LocalTaskConfig_IsExecutionEnabled() == 1);
    assert(LocalTaskConfig_IsDbSyncWriteEnabled() == 1);
    assert(LocalStorage_CanStore(1, 1, 1, 1) == 0);
    assert(LocalStorage_CanStore(3, 1, 1, 0) == 0);
    assert(LocalStorage_CanStore(3, 1, 1, 1) == 1);
    assert(LocalStorage_CanStore(1, 2, 1, 1) == 1);
    assert(LocalStorage_CanDrop("OUT000001", 1, 1, 1, 1) == 1);
    assert(LocalStorage_CanDrop("OUT000001", 1, 1, 1, 0) == 1);
    assert(LocalStorage_CanDrop("IN000001", 1, 1, 1, 1) == 0);
    assert(LocalStorage_CanDrop("IN000001", 3, 3, 1, 0) == 0);
    assert(LocalStorage_GetOutboundPoint(1, &hx, &hy) == 1 && hx == 1 && hy == 1);
    assert(LocalStorage_GetOutboundPoint(2, &hx, &hy) == 0);

    /* 2. 自定义多层交接点，并兼容忽略旧配置中已弃用的 reserved_passage_points */
    WriteTextFile(cfg_path,
        "# custom config\n"
        "execute_enable=0\n"
        "db_sync_write_enable=0\n"
        "handover_points=1/1/1, 2/3/2\n"
        "reserved_passage_points=3/1/1, 4/2/2\n");
    assert(LocalTaskConfig_Load(cfg_path) == 1);
    assert(LocalTaskConfig_IsExecutionEnabled() == 0);
    assert(LocalTaskConfig_IsDbSyncWriteEnabled() == 0);
    assert(LocalStorage_GetOutboundPoint(1, &hx, &hy) == 1 && hx == 1 && hy == 1);
    assert(LocalStorage_GetOutboundPoint(2, &hx, &hy) == 1 && hx == 2 && hy == 3);
    assert(LocalStorage_CanStore(2, 3, 2, 1) == 0);
    assert(LocalStorage_CanDrop("OUT000002", 2, 3, 2, 0) == 1);
    assert(LocalStorage_CanDrop("IN000002", 4, 2, 2, 0) == 0);

    /* 恢复默认供后续测试 */
    LocalTaskConfig_ResetDefaults();
    remove(cfg_path);
}

static void TestPositionStoreFormatsStateOneLocationAndBarcodeTrim(void)
{
    const char* csv6 = "build/test/pos6.csv";
    const char* csv7 = "build/test/pos7.csv";
    const char* csv8 = "build/test/pos8.csv";
    int state = -1, junction = -1, location = -1;
    char pallet[64] = {0};

    /* 1. 兼容旧版 6 列 CSV（含 UTF-8 BOM），未提供 location 时默认 !junction */
    WriteTextFile(csv6,
        "\xEF\xBB\xBFxyz,distance_x,distance_y,state,junction,RSSI\n"
        "1/1/1,0,0,0,0,-62\n"
        "1/2/1,0,1440,2,0,-58\n"
        "2/1/1,1040,0,0,1,\n");
    assert(DistanceInitLocal(csv6) == 1);
    assert(GetDistanceFromLocal("1/1/1", "1/2/1") == 1440);
    assert(PositionDataInitFromCsv(csv6) == 1);
    assert(PositionDataGetPointBinding(1, 2, 1, &state, &junction, pallet, sizeof(pallet)) == 1);
    assert(state == 2 && junction == 0 && pallet[0] == '\0');
    assert(PositionDataGetPointLocation(1, 2, 1, &location) == 1 && location == 1);
    assert(PositionDataGetPointLocation(2, 1, 1, &location) == 1 && location == 0);

    /* 2. 兼容 7 列 CSV（含尾随空格条码与 state=1 预约态） */
    WriteTextFile(csv7,
        "xyz,distance_x,distance_y,state,junction,RSSI,pallet_id\n"
        "1/1/1,0,0,0,0,-65,\n"
        "1/2/1,0,1440,1,0,-60,PES_RES_01   \n"
        "1/3/1,0,2880,2,0,-55,  00000000                        \n");
    assert(DistanceInitLocal(csv7) == 1);
    assert(PositionDataInitFromCsv(csv7) == 1);
    assert(PositionDataGetPointBinding(1, 2, 1, &state, &junction, pallet, sizeof(pallet)) == 1);
    assert(state == 1 && strcmp(pallet, "PES_RES_01") == 0);
    assert(PositionDataGetPointBinding(1, 3, 1, &state, &junction, pallet, sizeof(pallet)) == 1);
    assert(state == 2 && strcmp(pallet, "00000000") == 0);
    /* 本地操作绝不允许预占或篡改 PES 的 state=1 预约点位 */
    assert(PositionDataReservePointState(1, 2, 1, 1) == 0);
    assert(PositionDataUpdatePointBinding(1, 2, 1, 1, "PES_RES_01", 2, "P999") == 0);

    /* 3. 标准 8 列 CSV（含 location 列），验证落盘与热加载完整保留 */
    WriteTextFile(csv8,
        "\xEF\xBB\xBFxyz,distance_x,distance_y,state,junction,RSSI,pallet_id,location\n"
        "1/1/1,0,0,0,0,-65,,1\n"
        "1/2/1,0,1440,0,0,-60,,1\n"
        "2/1/1,1040,0,0,1,-58,,0\n"
        "3/1/1,2080,0,0,0,-55,,0\n"
        "3/2/1,2080,1440,2,0,-52,NoRead,1\n"
        "3/3/1,2080,2880,0,0,-50,,0\n");
    assert(DistanceInitLocal(csv8) == 1);
    assert(GetDistanceFromLocal("1/1/1", "3/1/1") == 2080);
    assert(PositionDataInitFromCsv(csv8) == 1);
    assert(PositionDataGetPointLocation(3, 1, 1, &location) == 1 && location == 0);
    assert(PositionDataGetPointLocation(3, 2, 1, &location) == 1 && location == 1);
    assert(PositionDataGetPointLocation(3, 3, 1, &location) == 1 && location == 0);

    /* 本地绑定提交 + RSSI 采样更新，验证 8 列落盘后 location 与 pallet_id 均不丢 */
    assert(PositionDataUpdatePointBinding(1, 2, 1, 0, "", 2, "P002") == 1);
    assert(PositionDataUpdateRssi(1, 2, 1, -48) == 1);
    assert(PositionDataReloadStatesDetailed() == POSITION_DATA_OK);
    assert(PositionDataGetPointBinding(1, 2, 1, &state, &junction, pallet, sizeof(pallet)) == 1);
    assert(state == 2 && strcmp(pallet, "P002") == 0);
    assert(PositionDataGetPointLocation(3, 3, 1, &location) == 1 && location == 0);

    /* PES 放货/取货缓存记录：放货置 2/空，取货置 0/空 */
    PositionDataRecordPesAction(1, 1, 1, 0);
    assert(PositionDataGetPointBinding(1, 1, 1, &state, &junction, pallet, sizeof(pallet)) == 1);
    assert(state == 2 && pallet[0] == '\0');
    PositionDataRecordPesAction(1, 1, 1, 1);
    assert(PositionDataGetPointBinding(1, 1, 1, &state, &junction, pallet, sizeof(pallet)) == 1);
    assert(state == 0 && pallet[0] == '\0');

    PositionDataClose();
    DistanceClose();
    remove(csv6);
    remove(csv7);
    remove(csv8);
}

static void TestRecoveryPlannerEightColBomRssiAndStateOneAvoidance(void)
{
    const char* map_path = "build/test/planner_8col_state1.csv";
    RecoveryPlanResult plan;
    char err[256] = {0};

    /* 构造 5x2 网格（带 UTF-8 BOM 的 8 列 CSV）：
     * 3/1/1 为 PES 预约态 state=1（载货必须绕开，空车可过），5/2/1 信号最强 (-45)。 */
    WriteTextFile(map_path,
        "\xEF\xBB\xBFxyz,distance_x,distance_y,state,junction,RSSI,pallet_id,location\n"
        "1/1/1,0,0,0,0,-70,,1\n"
        "2/1/1,1040,0,0,1,-65,,0\n"
        "3/1/1,2080,0,1,0,-60,PES_LOCK,1\n"
        "4/1/1,3120,0,0,1,-65,,0\n"
        "5/1/1,4160,0,0,0,-60,,1\n"
        "1/2/1,0,1440,0,0,-68,,1\n"
        "2/2/1,1040,1440,0,1,-62,,0\n"
        "3/2/1,2080,1440,0,0,-55,,1\n"
        "4/2/1,3120,1440,0,1,-52,,0\n"
        "5/2/1,4160,1440,0,0,-45,,1\n");

    /* 1. 7/8 列 CSV 应正确解析 RSSI 并选中信号最强点 5/2/1 (-45) */
    memset(&plan, 0, sizeof(plan));
    assert(RecoveryPlanner_Plan(map_path, 1, 1, 1, 0, &plan, err, sizeof(err)) == RECOVERY_PLAN_OK);
    assert(plan.target_rssi == -45);
    assert(plan.points[plan.count - 1].x == 5 && plan.points[plan.count - 1].y == 2);
    RecoveryPlanner_FreeResult(&plan);

    /* 2. 载货从 1/1/1 到 5/1/1 必须绕开 state=1 的 3/1/1（改道 y=2 再回 5/1/1） */
    memset(&plan, 0, sizeof(plan));
    assert(RecoveryPlanner_PlanToTarget(map_path, 1, 1, 1, 1, 5, 1, 1, &plan, err, sizeof(err)) == RECOVERY_PLAN_OK);
    for (size_t i = 0; i < plan.count; ++i)
        assert(!(plan.points[i].x == 3 && plan.points[i].y == 1));
    RecoveryPlanner_FreeResult(&plan);

    /* 3. 载货直接以 state=1 点为目标必须报 TARGET_BLOCKED */
    memset(&plan, 0, sizeof(plan));
    assert(RecoveryPlanner_PlanToTarget(map_path, 1, 1, 1, 1, 3, 1, 1, &plan, err, sizeof(err)) == RECOVERY_PLAN_TARGET_BLOCKED);

    /* 4. 空车从 1/1/1 到 5/1/1 可以直线穿过 state=1 的 3/1/1 */
    memset(&plan, 0, sizeof(plan));
    assert(RecoveryPlanner_PlanToTarget(map_path, 1, 1, 1, 0, 5, 1, 1, &plan, err, sizeof(err)) == RECOVERY_PLAN_OK);
    assert(plan.total_distance == 4160);
    RecoveryPlanner_FreeResult(&plan);

    remove(map_path);
}

static void TestInboundSkipsNonLocationAndStateOnePoints(void)
{
    const char* map_path = "build/test/inbound_loc_map.csv";
    const char* sku_path = "build/test/inbound_loc_sku.csv";
    const char* task_path = "build/test/inbound_loc_task.csv";
    FILE* fp;
    char line[256];
    int saw_5_1_1 = 0;

    /* 模拟环穿 demo：3/1/1 location=0，3/2/1 state=1(PES预约)，5/1/1 location=1 且 state=0 */
    WriteTextFile(map_path,
        "xyz,distance_x,distance_y,state,junction,RSSI,pallet_id,location\n"
        "1/1/1,0,0,0,0,-50,,1\n"
        "2/1/1,1040,0,0,1,-50,,0\n"
        "3/1/1,2080,0,0,0,-50,,0\n"
        "4/1/1,3120,0,0,1,-50,,0\n"
        "5/1/1,4160,0,0,0,-50,,1\n"
        "1/2/1,0,1440,1,0,-50,PES_LOCK,1\n"
        "2/2/1,1040,1440,0,1,-50,,0\n"
        "3/2/1,2080,1440,0,0,-50,,0\n");
    WriteTextFile(sku_path,
        "pallet_id,cargo_type,start_point,current_segment,status,target_point,task_id,error_code\n"
        "P100,托盘,1/1/1,入库点,0,,,\n");
    WriteTextFile(task_path,
        "task_id,parent_task_id,pallet_id,device,task_type,task_category,sequence_no,start_point,target_point,status,retry_count,error_code\n");

    LocalTaskConfig_ResetDefaults();
    LocalTaskConfig_SetExecutionEnabled(0); /* 仅分配不执行真实动作 */
    assert(PositionDataInitFromCsv(map_path) == 1);
    assert(LocalInbound_RunPendingOnce(sku_path, task_path, map_path) == 0);

    /* 1/2/1 是 state=1，3/1/1 与 3/2/1 是 location=0，唯一合法候选应为 5/1/1 */
    fp = fopen(sku_path, "r");
    assert(fp != NULL);
    while (fgets(line, sizeof(line), fp))
        if (strstr(line, ",5/1/1,IN000001,") != NULL)
            saw_5_1_1 = 1;
    fclose(fp);
    assert(saw_5_1_1 == 1);

    PositionDataClose();
    LocalTaskConfig_ResetDefaults();
    remove(map_path);
    remove(sku_path);
    remove(task_path);
}

static void TestSilentPendingCheckForPesMode(void)
{
    const char* sku_path = "build/test/sku_silent_check.csv";

    /* 文件不存在时静默返回 0（不干扰 PES） */
    remove(sku_path);
    assert(LocalInbound_HasPendingWork(sku_path) == 0);

    /* 只有表头返回 0 */
    WriteTextFile(sku_path,
        "pallet_id,cargo_type,start_point,current_segment,status,target_point,task_id,error_code\n");
    assert(LocalInbound_HasPendingWork(sku_path) == 0);

    /* 稳态已存储记录返回 0 */
    WriteTextFile(sku_path,
        "pallet_id,cargo_type,start_point,current_segment,status,target_point,task_id,error_code\n"
        "P001,托盘,1/1/1,货位,已存储,1/2/1,IN000001,\n");
    assert(LocalInbound_HasPendingWork(sku_path) == 0);

    /* 清空终点触发出库时返回 1 */
    WriteTextFile(sku_path,
        "pallet_id,cargo_type,start_point,current_segment,status,target_point,task_id,error_code\n"
        "P001,托盘,1/1/1,货位,已存储,,IN000001,\n");
    assert(LocalInbound_HasPendingWork(sku_path) == 1);

    /* 新增入库待办返回 1 */
    WriteTextFile(sku_path,
        "pallet_id,cargo_type,start_point,current_segment,status,target_point,task_id,error_code\n"
        "P002,托盘,1/1/1,入库点,0,,,\n");
    assert(LocalInbound_HasPendingWork(sku_path) == 1);

    remove(sku_path);
}

int main(void)
{
    assert(sizeof(ShuttleLocalStatePacket) == 36);
    TestLocalTaskConfigAndMultiLayerHandover();
    TestPositionStoreFormatsStateOneLocationAndBarcodeTrim();
    TestRecoveryPlannerEightColBomRssiAndStateOneAvoidance();
    TestInboundSkipsNonLocationAndStateOnePoints();
    TestSilentPendingCheckForPesMode();
    puts("ros2_compat_integration_test: PASS");
    return 0;
}
