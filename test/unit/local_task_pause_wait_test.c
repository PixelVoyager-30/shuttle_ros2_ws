#include <assert.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* 单元测试不依赖实际磁盘刷写；生产实现仍调用RK3588的POSIX fsync。 */
int fsync(int fd) { (void)fd; return 0; }
static int TestAtomicRename(const char* from, const char* to)
{
    remove(to);
    return rename(from, to);
}
#define rename TestAtomicRename

#define LOCAL_TASK_PLANNER_UNIT_TEST 1
#include "local_task_planner_compile_stubs.h"
#include "../../src/shuttle_core/src/app/local_task_planner.c"

/* 为直接构造LocalTaskInput的测试补齐task_data.csv四行子任务结构。 */
static void PopulateTestTaskRows(LocalTaskList* list)
{
    static const char* categories[4] = {"移动", "取货", "移动", "放货"};
    size_t group;
    assert(list && list->items && list->count > 0);
    list->row_count = list->count * 4;
    list->rows = calloc(list->row_count, sizeof(*list->rows));
    assert(list->rows != NULL);
    for (group = 0; group < list->count; ++group)
    {
        LocalTaskInput* task = &list->items[group];
        strcpy(task->pallet_id, "TEST");
        task->row_start = group * 4;
        for (size_t child = 0; child < 4; ++child)
        {
            LocalTaskBusinessRow* row = &list->rows[group * 4 + child];
            snprintf(row->task_id, sizeof(row->task_id), "%.59s-%02lu", task->task_id,
                     (unsigned long)(child + 1));
            strcpy(row->parent_task_id, task->task_id);
            strcpy(row->pallet_id, "TEST");
            strcpy(row->device, "穿梭板");
            strcpy(row->task_type, "入库");
            strcpy(row->task_category, categories[child]);
            row->sequence_no = (int)child + 1;
            if (child == 0) strcpy(row->start_point, "AUTO");
            else snprintf(row->start_point, sizeof(row->start_point), "%d/%d/%d",
                          child < 3 ? task->pickup.x : task->dropoff.x,
                          child < 3 ? task->pickup.y : task->dropoff.y,
                          child < 3 ? task->pickup.z : task->dropoff.z);
            snprintf(row->target_point, sizeof(row->target_point), "%d/%d/%d",
                     child < 2 ? task->pickup.x : task->dropoff.x,
                     child < 2 ? task->pickup.y : task->dropoff.y,
                     child < 2 ? task->pickup.z : task->dropoff.z);
            row->task_status = task->task_status == LOCAL_TASK_STATUS_COMPLETED ?
                LOCAL_TASK_STATUS_COMPLETED : LOCAL_TASK_STATUS_PENDING;
        }
        if (task->task_status == LOCAL_TASK_STATUS_RUNNING ||
            task->task_status == LOCAL_TASK_STATUS_FAILED)
            list->rows[group * 4].task_status = task->task_status;
    }
}
#undef rename

local_task_compile_ram_data_t RamData;
pthread_mutex_t RamData_mutex = PTHREAD_MUTEX_INITIALIZER;

static scan_data_t g_fake_scan;
static int g_scan_reads;
static int g_stop_after_reads;
static int g_move_fault_scenario;
static int g_move_dispatches;
static int g_replans;
static int g_pickup_state;
static int g_dropoff_state;
static int g_position_reload_ok;
static int g_load_dispatches;
static int g_pickup_fail_once;
static int g_io_front;
static int g_io_back;
static const char* g_condition_map_path;
static int g_point_reserved;
static int g_reserve_calls;
static int g_release_calls;
static int g_position_reloads;
static int g_move_load_change, g_normal_moves, g_commit_ok;
static int g_scan_wrong_after_move;
static int g_segment_fixture, g_segment_middle_state, g_segment_missing;
static int g_segment_bad_binding;

static void WriteConditionMap(const char* path, int pickup_state, int dropoff_state)
{
    FILE* output;

    if (!path)
        return;
    output = fopen(path, "w");
    assert(output != NULL);
    assert(fprintf(output,
                   "xyz,distance_x,distance_y,state,junction,RSSI,pallet_id,location\n"
                   "1/1/1,0,0,0,0,-50,,1\n"
                   "2/3/1,1000,1000,%d,0,-50,%s,1\n"
                   "3/3/1,2000,1000,%d,0,-50,%s,1\n",
                   pickup_state, pickup_state == 2 ? "TEST" : "",
                   dropoff_state, dropoff_state == 2 ? "TEST" : "") > 0);
    assert(fclose(output) == 0);
}

void Get_Scan_Data(scan_data_t* data)
{
    ++g_scan_reads;
    if (g_stop_after_reads > 0 && g_scan_reads >= g_stop_after_reads)
        g_local_task_stop_requested = 1;
    *data = g_fake_scan;
}

int Get_IO_Data(IO_rec_data_t* data)
{
    data->Front_thing = g_io_front;
    data->Back_thing = g_io_back;
    return 0;
}

int usleep(unsigned int microseconds)
{
    (void)microseconds;
    return 0;
}

long long GetMonotonicTimeMs(void) { static long long tick; return ++tick * 50; }

int RecoveryPlanner_PlanToTarget(
    const char* csv_file, int start_x, int start_y, int start_z, int hasrack,
    int target_x, int target_y, int target_z,
    RecoveryPlanResult* out_result, char* error_text, size_t error_text_size)
{
    RecoveryPathPoint* points;

    (void)csv_file; (void)hasrack; (void)error_text; (void)error_text_size;
    ++g_replans;
    points = (RecoveryPathPoint*)calloc(2, sizeof(*points));
    if (!points)
        return RECOVERY_PLAN_NO_MEMORY;
    points[0].x = start_x;
    points[0].y = start_y;
    points[0].z = start_z;
    points[1].x = target_x;
    points[1].y = target_y;
    points[1].z = target_z;
    out_result->points = points;
    out_result->count = 2;
    out_result->waypoints = (RecoveryPathPoint*)calloc(2, sizeof(*points));
    if (!out_result->waypoints)
    {
        free(points);
        memset(out_result, 0, sizeof(*out_result));
        return RECOVERY_PLAN_NO_MEMORY;
    }
    memcpy(out_result->waypoints, points, 2 * sizeof(*points));
    out_result->waypoint_count = 2;
    return RECOVERY_PLAN_OK;
}

void RecoveryPlanner_FreeResult(RecoveryPlanResult* result)
{
    if (result)
    {
        free(result->points);
        free(result->waypoints);
        memset(result, 0, sizeof(*result));
    }
}

int LocalMove_Dispatch(const LocalMovePoint* start, const LocalMovePoint* end,
                       int hasrack, int destination_junction)
{
    (void)start; (void)hasrack; (void)destination_junction;
    ++g_move_dispatches;
    LocalExecution_Accept();
    if (g_move_load_change) {
        RamData.hasrack = !hasrack;
        RamData.run_begin = 1;
        RamData.taskResult = 1;
        return LOCAL_MOVE_DISPATCHED;
    }
    if (g_normal_moves) {
        RamData.TP_target_point[0] = end->x;
        RamData.TP_target_point[1] = end->y;
        RamData.TP_target_point[2] = end->z;
        RamData.run_begin = order_stop;
        RamData.taskResult = 0;
        ++g_fake_scan.valid_sequence;
        g_fake_scan.scan_flag = 1;
        g_fake_scan.commu_timeout = 0;
        g_fake_scan.x = g_scan_wrong_after_move ? start->x : end->x;
        g_fake_scan.y = g_scan_wrong_after_move ? start->y : end->y;
        g_fake_scan.z = g_scan_wrong_after_move ? start->z : end->z;
        if (g_normal_moves == 2) LocalExecution_Invalidate();
        return LOCAL_MOVE_DISPATCHED;
    }
    if (!g_move_fault_scenario)
        return LOCAL_MOVE_ERROR;
    RamData.err_total = 1;
    RamData.Err_state[1] = 0x10; /* Err_scan */
    RamData.web_mode = 0;
    RamData.run_begin = order_stop;
    return LOCAL_MOVE_DISPATCHED;
}

int LocalLoadAction_Dispatch(const LocalMovePoint* point,
                             int action, int destination_junction)
{
    (void)point; (void)destination_junction;
    assert(g_point_reserved == 1);
    ++g_load_dispatches;
    LocalExecution_Accept();
    if (action == LOCAL_LOAD_PICKUP && g_pickup_fail_once &&
        g_load_dispatches == 1)
    {
        RamData.err_total = 1;
        RamData.Err_state[1] = 0x80; /* Err_takerack */
        RamData.web_mode = 0;
        RamData.run_begin = order_stop;
        RamData.taskResult = 0x03;
        return LOCAL_MOVE_DISPATCHED;
    }
    RamData.hasrack = action == LOCAL_LOAD_PICKUP ? 1 : 0;
    RamData.jack_dir = action == LOCAL_LOAD_PICKUP ? 3 : 2;
    RamData.taskResult = 0;
    RamData.run_begin = order_stop;
    return LOCAL_MOVE_DISPATCHED;
}

PositionDataResult PositionDataReloadStatesDetailed(void) {
    ++g_position_reloads;
    return g_position_reload_ok ? POSITION_DATA_OK : POSITION_DATA_INVALID_DATA;
}
PositionDataResult PositionDataCheckStorageWritable(void) {
    return POSITION_DATA_OK;
}
const char* PositionDataResultText(PositionDataResult result) {
    return result == POSITION_DATA_OK ? "OK" : "ERROR";
}

int PositionDataReservePointState(unsigned int x, unsigned int y, unsigned int z,
                                  int expected_state)
{
    int state = -1;
    ++g_reserve_calls;
    if (g_point_reserved ||
        !PositionDataGetPointState(x, y, z, &state, NULL) ||
        state != expected_state)
        return 0;
    g_point_reserved = 1;
    return 1;
}

void PositionDataReleasePointStateReservation(unsigned int x, unsigned int y,
                                              unsigned int z)
{
    (void)x; (void)y; (void)z;
    assert(g_point_reserved == 1);
    g_point_reserved = 0;
    ++g_release_calls;
}

int PositionDataGetPointState(unsigned int x, unsigned int y, unsigned int z,
                              int* out_state, int* out_junction)
{
    (void)z;
    if (!out_state && !out_junction)
        return 0;
    if (g_segment_fixture && y == 1 && z == 1 && x >= 1 && x <= 5)
    {
        if (x == 3 && g_segment_missing) return 0;
        if (out_state) *out_state = x == 3 ? g_segment_middle_state : 0;
        if (out_junction) *out_junction = x == 2 || x == 4;
        return 1;
    }
    if (x == 2 && y == 3)
    {
        if (out_state) *out_state = g_pickup_state;
        if (out_junction) *out_junction = 0;
        return 1;
    }
    if (x == 3 && y == 3)
    {
        if (out_state) *out_state = g_dropoff_state;
        if (out_junction) *out_junction = 0;
        return 1;
    }
    return 0;
}

int PositionDataGetPointLocation(unsigned int x, unsigned int y, unsigned int z,
                                 int* out_location)
{
    int state = 0;
    int junction = 0;
    if (!out_location)
        return 0;
    /* 对齐真实数据库：3/1/1 为非货位通道点(location=0)。 */
    if (x == 3 && y == 1 && z == 1)
    {
        *out_location = 0;
        return 1;
    }
    if (!PositionDataGetPointState(x, y, z, &state, &junction))
        return 0;
    *out_location = (junction == 0) ? 1 : 0;
    return 1;
}

int PositionDataUpdatePointState(unsigned int x, unsigned int y, unsigned int z,
                                 int expected_state, int new_state)
{
    int* state = x == 2 && y == 3 ? &g_pickup_state : x == 3 && y == 3 ? &g_dropoff_state : NULL;
    (void)z;
    if (!g_commit_ok || !state || *state != expected_state) return 0;
    *state = new_state;
    WriteConditionMap(g_condition_map_path, g_pickup_state, g_dropoff_state);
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
             *out_state == 2 ? "TEST" : "");
    if (g_segment_fixture && x == 3 && g_segment_bad_binding)
        snprintf(out_pallet_id, pallet_id_size, "TEST");
    return 1;
}

int PositionDataUpdatePointBinding(unsigned int x, unsigned int y, unsigned int z,
                                   int expected_state, const char* expected_pallet_id,
                                   int new_state, const char* new_pallet_id)
{
    (void)expected_pallet_id;
    (void)new_pallet_id;
    return PositionDataUpdatePointState(x, y, z, expected_state, new_state);
}

int Task_IsLocalExecutionEnabled(void) { return 1; }

static void ResetReadyVehicle(void)
{
    memset(&RamData, 0, sizeof(RamData));
    memset(&g_fake_scan, 0, sizeof(g_fake_scan));
    RamData.run_begin = order_stop;
    RamData.run_mode = 1;
    RamData.web_mode = 1;
    RamData.jack_dir = 2;
    g_fake_scan.valid_sequence = 10;
    g_scan_reads = 0;
    g_stop_after_reads = 0;
    g_move_fault_scenario = 0;
    g_move_dispatches = 0;
    g_replans = 0;
    g_pickup_state = 2;
    g_dropoff_state = 0;
    g_position_reload_ok = 1;
    g_load_dispatches = 0;
    g_pickup_fail_once = 0;
    g_io_front = 0;
    g_io_back = 0;
    g_condition_map_path = NULL;
    g_point_reserved = 0;
    g_reserve_calls = 0;
    g_release_calls = 0;
    g_position_reloads = 0;
    g_move_load_change = g_normal_moves = g_commit_ok = 0;
    g_scan_wrong_after_move = 0;
    g_segment_fixture = g_segment_middle_state = g_segment_missing = 0;
    g_segment_bad_binding = 0;
    LocalExecution_Invalidate();
    g_local_task_stop_requested = 0;
    g_confirmed_nonjunction_handoff.valid = 0;
    g_local_task_recovery_generation = 0;
    g_local_task_recovery_status = LOCAL_TASK_RECOVERY_IDLE;
    memset(&g_local_task_exception, 0, sizeof(g_local_task_exception));
}

static void TestTaskStatusTextMapping(void)
{
    int status = -1;
    char chinese_row[] = "T001-01,T001,P001,穿梭板,入库,移动,1,AUTO,1/2/1,未完成,0,";
    char legacy_row[] = "T002-01,T002,P002,穿梭板,入库,移动,1,AUTO,3/3/1,2,0,";
    LocalTaskBusinessRow row;

    assert(strcmp(TaskStatusText(LOCAL_TASK_STATUS_PENDING), "未完成") == 0);
    assert(strcmp(TaskStatusText(LOCAL_TASK_STATUS_RUNNING), "执行中") == 0);
    assert(strcmp(TaskStatusText(LOCAL_TASK_STATUS_COMPLETED), "已完成") == 0);
    assert(strcmp(TaskStatusText(LOCAL_TASK_STATUS_FAILED), "失败") == 0);
    assert(TaskStatusText(99) == NULL);

    assert(ParseTaskStatus("未完成", &status) &&
           status == LOCAL_TASK_STATUS_PENDING);
    assert(ParseTaskStatus("执行中", &status) &&
           status == LOCAL_TASK_STATUS_RUNNING);
    assert(ParseTaskStatus("已完成", &status) &&
           status == LOCAL_TASK_STATUS_COMPLETED);
    assert(ParseTaskStatus("失败", &status) &&
           status == LOCAL_TASK_STATUS_FAILED);
    assert(ParseTaskStatus("2", &status) &&
           status == LOCAL_TASK_STATUS_COMPLETED);
    assert(!ParseTaskStatus("完成", &status));
    assert(!ParseTaskStatus("4", &status));

    memset(&row, 0, sizeof(row));
    assert(ParseTaskRow(chinese_row, &row));
    assert(row.task_status == LOCAL_TASK_STATUS_PENDING);
    memset(&row, 0, sizeof(row));
    assert(ParseTaskRow(legacy_row, &row));
    assert(row.task_status == LOCAL_TASK_STATUS_COMPLETED);
}

static void TestTaskStatusWritesChinese(void)
{
    const char* path = "build/test/local_task_status_output.csv";
    LocalTaskInput item;
    LocalTaskList list;
    FILE* input;
    char line[256];

    memset(&item, 0, sizeof(item));
    memset(&list, 0, sizeof(list));
    strcpy(item.task_id, "T001");
    item.initial_hasrack = 0;
    item.pickup.x = 1;
    item.pickup.y = 2;
    item.pickup.z = 1;
    item.dropoff.x = 3;
    item.dropoff.y = 3;
    item.dropoff.z = 1;
    item.task_status = LOCAL_TASK_STATUS_RUNNING;
    list.items = &item;
    list.count = 1;
    PopulateTestTaskRows(&list);

    remove(path);
    remove("build/test/local_task_status_output.csv.tmp");
    assert(WriteTaskListAtomic(path, &list));
    input = fopen(path, "r");
    assert(input != NULL);
    assert(fgets(line, sizeof(line), input) != NULL);
    assert(fgets(line, sizeof(line), input) != NULL);
    fclose(input);
    assert(strstr(line, ",执行中") != NULL);
    free(list.rows);
    remove(path);
}

/* 网页异常恢复已移除：MOVE 故障与转弯板扫码冲突均应直接失败退出，不挂起等待。 */
static void TestMoveFaultFailsImmediatelyWithoutRecoveryWait(void)
{
    RecoveryPathPoint initial_waypoints[2];
    RecoveryPlanResult initial_plan;
    LocalTaskPoint target = {3, 1, 1};
    LocalTaskExecutionContext context;
    LocalTaskExceptionSnapshot snapshot;
    LocalTaskInput task = {0};

    ResetReadyVehicle();
    strcpy(task.task_id, "IN_MOVE_FAIL");
    memset(&initial_plan, 0, sizeof(initial_plan));
    memset(&context, 0, sizeof(context));
    memset(initial_waypoints, 0, sizeof(initial_waypoints));
    initial_waypoints[0].x = 1;
    initial_waypoints[0].y = 1;
    initial_waypoints[0].z = 1;
    initial_waypoints[1].x = 3;
    initial_waypoints[1].y = 1;
    initial_waypoints[1].z = 1;
    initial_plan.waypoints = initial_waypoints;
    initial_plan.waypoint_count = 2;
    RamData.TP_target_point[0] = 1;
    RamData.TP_target_point[1] = 1;
    RamData.TP_target_point[2] = 1;
    context.phase = LOCAL_TASK_PHASE_MOVE_TO_PICKUP;
    context.active_task = &task;
    g_move_fault_scenario = 1;

    assert(ExecuteMovePhase(1, "unused.csv", &target, 0,
                            &initial_plan, &context) ==
           LOCAL_TASK_EXEC_FAILED);
    assert(g_move_dispatches == 1);
    assert(g_replans == 0);
    LocalTaskPlanner_GetExceptionSnapshot(&snapshot);
    assert(snapshot.state == LOCAL_TASK_RECOVERY_VALIDATION_FAILED);
    assert(snapshot.phase == LOCAL_TASK_BUSINESS_MOVE_TO_PICKUP);
    assert(snapshot.reason == LOCAL_TASK_EXCEPTION_NOT_ARRIVED);
    assert(snapshot.resumable == 0);
    assert(strcmp(snapshot.task_id, "IN_MOVE_FAIL") == 0);

    /* 转弯板终点扫码冲突也直接返回失败并标注 STATE_INCONSISTENT。 */
    ResetReadyVehicle();
    initial_waypoints[0].x = 2; initial_waypoints[0].y = 1; initial_waypoints[0].z = 1;
    initial_waypoints[1].x = 3; initial_waypoints[1].y = 1; initial_waypoints[1].z = 1;
    initial_waypoints[1].junction = 1;
    RamData.TP_target_point[0] = 2;
    RamData.TP_target_point[1] = 1;
    RamData.TP_target_point[2] = 1;
    g_normal_moves = 1;
    g_scan_wrong_after_move = 1;
    memset(&context, 0, sizeof(context));
    context.phase = LOCAL_TASK_PHASE_MOVE_TO_DROPOFF;
    context.active_task = &task;
    assert(ExecuteMovePhase(3, "unused.csv", &target, 0,
                            &initial_plan, &context) ==
           LOCAL_TASK_EXEC_FAILED);
    LocalTaskPlanner_GetExceptionSnapshot(&snapshot);
    assert(snapshot.phase == LOCAL_TASK_BUSINESS_MOVE_TO_DROPOFF);
    assert(snapshot.reason == LOCAL_TASK_EXCEPTION_STATE_INCONSISTENT);
    assert(snapshot.resumable == 0);
}

/* 放货点已被占时不下发动作、不阻塞等待，立即返回失败并记录 DROPOFF_OCCUPIED。 */
static void TestOccupiedDropoffFailsImmediatelyWithoutDispatch(void)
{
    LocalTaskInput task;
    LocalTaskExecutionContext context;
    LocalTaskExceptionSnapshot snapshot;

    ResetReadyVehicle();
    memset(&task, 0, sizeof(task));
    strcpy(task.task_id, "IN_DROP_OCC");
    strcpy(task.pallet_id, "TEST");
    memset(&context, 0, sizeof(context));
    task.pickup.x = 2; task.pickup.y = 3; task.pickup.z = 1;
    task.dropoff.x = 3; task.dropoff.y = 3; task.dropoff.z = 1;
    RamData.TP_target_point[0] = 3;
    RamData.TP_target_point[1] = 3;
    RamData.TP_target_point[2] = 1;
    RamData.hasrack = 1;
    RamData.jack_dir = 3;
    g_io_front = 1;
    g_dropoff_state = 2;
    context.phase = LOCAL_TASK_PHASE_DROPOFF;
    context.active_task = &task;

    assert(ExecuteLoadPhase(4, &task, &task.dropoff,
                            LOCAL_LOAD_DROPOFF, 0, &context) ==
           LOCAL_TASK_EXEC_FAILED);
    assert(g_load_dispatches == 0);
    assert(g_reserve_calls == 0);
    assert(g_release_calls == 0);
    LocalTaskPlanner_GetExceptionSnapshot(&snapshot);
    assert(snapshot.state == LOCAL_TASK_RECOVERY_VALIDATION_FAILED);
    assert(snapshot.phase == LOCAL_TASK_BUSINESS_DROPOFF);
    assert(snapshot.reason == LOCAL_TASK_EXCEPTION_DROPOFF_OCCUPIED);
    assert(snapshot.resumable == 0);
}

/* 取货动作失败后不重发、不挂起，立即失败并记录 PICKUP_FAILED。 */
static void TestPickupFailureFailsImmediatelyWithoutRetry(void)
{
    LocalTaskInput task;
    LocalTaskExecutionContext context;
    LocalTaskExceptionSnapshot snapshot;

    ResetReadyVehicle();
    memset(&task, 0, sizeof(task));
    strcpy(task.task_id, "IN_PICK_FAIL");
    strcpy(task.pallet_id, "TEST");
    memset(&context, 0, sizeof(context));
    task.pickup.x = 2; task.pickup.y = 3; task.pickup.z = 1;
    task.dropoff.x = 3; task.dropoff.y = 3; task.dropoff.z = 1;
    RamData.TP_target_point[0] = 2;
    RamData.TP_target_point[1] = 3;
    RamData.TP_target_point[2] = 1;
    g_pickup_fail_once = 1;
    context.phase = LOCAL_TASK_PHASE_PICKUP;
    context.active_task = &task;

    assert(ExecuteLoadPhase(2, &task, &task.pickup,
                            LOCAL_LOAD_PICKUP, 0, &context) ==
           LOCAL_TASK_EXEC_FAILED);
    assert(g_load_dispatches == 1);
    assert(g_reserve_calls == 1);
    assert(g_release_calls == 1);
    assert(g_point_reserved == 0);
    assert(RamData.hasrack == 0);
    LocalTaskPlanner_GetExceptionSnapshot(&snapshot);
    assert(snapshot.phase == LOCAL_TASK_BUSINESS_PICKUP);
    assert(snapshot.reason == LOCAL_TASK_EXCEPTION_PICKUP_FAILED);
    assert(snapshot.resumable == 0);
}

/* 规划前发现 A 点无货时不再等待人工恢复，直接将 task_data.csv 标为失败并退出。 */
static void TestPreflightBlockedMarksTaskFailedImmediately(void)
{
    const char* task_path = "build/test/local_task_block_status.csv";
    const char* map_path = "build/test/local_task_block_map.csv";
    LocalTaskInput task = {0};
    LocalTaskList list = {0};
    LocalTaskExceptionSnapshot snapshot;
    char error[256] = {0};

    ResetReadyVehicle();
    strcpy(task.task_id, "BLOCKED");
    strcpy(task.pallet_id, "TEST");
    task.pickup = (LocalTaskPoint){2, 3, 1};
    task.dropoff = (LocalTaskPoint){3, 3, 1};
    task.task_status = LOCAL_TASK_STATUS_PENDING;
    list.items = &task;
    list.count = 1;
    PopulateTestTaskRows(&list);
    RamData.TP_target_point[0] = 1;
    RamData.TP_target_point[1] = 1;
    RamData.TP_target_point[2] = 1;
    g_fake_scan.scan_flag = 1;
    g_fake_scan.x = 1;
    g_fake_scan.y = 1;
    g_fake_scan.z = 1;
    g_pickup_state = 0;
    WriteConditionMap(map_path, 0, 0);
    remove(task_path);
    assert(WriteTaskListAtomic(task_path, &list));
    free(list.rows);
    memset(&list, 0, sizeof(list));

    assert(LocalTaskPlanner_RunTaskOnce(task_path, map_path, "BLOCKED") == -1);
    assert(g_move_dispatches == 0 && g_load_dispatches == 0);
    assert(ReadTaskList(task_path, &list, error, sizeof(error)));
    assert(list.count == 1 && list.items[0].task_status == LOCAL_TASK_STATUS_FAILED);
    FreeTaskList(&list);
    LocalTaskPlanner_GetExceptionSnapshot(&snapshot);
    assert(snapshot.state == LOCAL_TASK_RECOVERY_VALIDATION_FAILED);
    assert(snapshot.reason == LOCAL_TASK_EXCEPTION_PICKUP_EMPTY);
    assert(snapshot.resumable == 0);
    remove(task_path);
    remove(map_path);
}

static void TestStopRequestedReturnsStoppedOnException(void)
{
    LocalTaskExecutionContext context = {0};
    LocalTaskInput task = {0};

    ResetReadyVehicle();
    context.phase = LOCAL_TASK_PHASE_MOVE_TO_PICKUP;
    context.active_task = &task;
    g_local_task_stop_requested = 1;
    assert(WaitForRecoverableResume(&context, NULL) == LOCAL_TASK_EXEC_STOPPED);
    assert(WaitForTaskCondition(&context, &task, LOCAL_TASK_CONDITION_PICKUP,
                                0, NULL, NULL) == LOCAL_TASK_EXEC_STOPPED);
}

static void TestPickupMissingWithOtherErrorPausesTask(void)
{
    LocalTaskInput task;

    ResetReadyVehicle();
    memset(&task, 0, sizeof(task));
    strcpy(task.pallet_id, "TEST");
    task.pickup.x = 2; task.pickup.y = 3; task.pickup.z = 1;
    task.dropoff.x = 3; task.dropoff.y = 3; task.dropoff.z = 1;
    RamData.TP_target_point[0] = 2;
    RamData.TP_target_point[1] = 3;
    RamData.TP_target_point[2] = 1;
    RamData.err_total = 1;
    RamData.Err_state[1] = 0x80; /* Err_takerack */
    RamData.Err_state[0] = 0x01; /* 同时急停 */

    assert(ExecuteLoadAction(2, &task, &task.pickup,
                             LOCAL_LOAD_PICKUP, 0) ==
           LOCAL_TASK_EXEC_PAUSED);
    assert(g_load_dispatches == 0);
    assert(g_reserve_calls == 0);
    assert(g_release_calls == 0);
}

static void TestPositionReloadFailureRejectsLoadDispatch(void)
{
    LocalTaskInput task = {0};

    ResetReadyVehicle();
    strcpy(task.pallet_id, "TEST");
    task.pickup = (LocalTaskPoint){2, 3, 1};
    task.dropoff = (LocalTaskPoint){3, 3, 1};
    RamData.TP_target_point[0] = 2;
    RamData.TP_target_point[1] = 3;
    RamData.TP_target_point[2] = 1;
    g_position_reload_ok = 0;
    assert(ExecuteLoadAction(2, &task, &task.pickup, LOCAL_LOAD_PICKUP, 0) ==
           LOCAL_TASK_EXEC_FAILED);
    assert(g_load_dispatches == 0);
}

static void TestMoveLoadMismatchRequestsAbort(void)
{
    RecoveryPathPoint points[2] = {{0}};
    RecoveryPlanResult plan = {0};
    ResetReadyVehicle();
    points[0].x=1; points[0].y=1; points[0].z=1;
    points[1].x=2; points[1].y=1; points[1].z=1;
    plan.waypoints=points; plan.waypoint_count=2;
    RamData.TP_target_point[0]=1; RamData.TP_target_point[1]=1; RamData.TP_target_point[2]=1;
    g_move_load_change=1;
    assert(ExecuteMovePlan(1,&plan,0,NULL) == LOCAL_TASK_EXEC_FAILED);
    assert(g_move_dispatches == 1 && LocalExecution_TakeAbort());
    ResetReadyVehicle();
    RamData.TP_target_point[0]=1; RamData.TP_target_point[1]=1; RamData.TP_target_point[2]=1;
    g_normal_moves=2; /* reset invalidates even a success-shaped state */
    assert(ExecuteMovePlan(1,&plan,0,NULL) == LOCAL_TASK_EXEC_FAILED);
    assert(g_move_dispatches == 1 && !LocalExecution_TakeAbort());
}

/* 非转弯板1/1/1无定位板：经过2/1/1后保留旧扫码也应允许电机到位。 */
static void TestMoveArrivalAtNonJunctionIgnoresOldScan(void)
{
    RecoveryPathPoint points[2] = {{0}};
    RecoveryPlanResult plan = {0};
    ResetReadyVehicle();
    points[0].x = 2; points[0].y = 1; points[0].z = 1;
    points[1].x = 1; points[1].y = 1; points[1].z = 1;
    points[1].junction = 0;
    plan.waypoints = points; plan.waypoint_count = 2;
    RamData.TP_target_point[0] = 2;
    RamData.TP_target_point[1] = 1;
    RamData.TP_target_point[2] = 1;
    g_normal_moves = 1;
    g_scan_wrong_after_move = 1;
    assert(ExecuteMovePlan(1, &plan, 0, NULL) == LOCAL_TASK_EXEC_SUCCESS);
    assert(g_move_dispatches == 1);
}

/* 转弯板终点必须有本段下发后的匹配扫码，不能只凭电机到位。 */
static void TestMoveArrivalRequiresFreshMatchingScan(void)
{
    RecoveryPathPoint points[2] = {{0}};
    RecoveryPlanResult plan = {0};
    ResetReadyVehicle();
    points[0].x = 2; points[0].y = 1; points[0].z = 1;
    points[1].x = 3; points[1].y = 1; points[1].z = 1;
    points[1].junction = 1;
    plan.waypoints = points; plan.waypoint_count = 2;
    RamData.TP_target_point[0] = 2;
    RamData.TP_target_point[1] = 1;
    RamData.TP_target_point[2] = 1;
    g_normal_moves = 1;
    g_scan_wrong_after_move = 1;
    assert(ExecuteMovePlan(1, &plan, 0, NULL) == LOCAL_TASK_EXEC_SCAN_MISMATCH);
    assert(g_move_dispatches == 1);
    ResetReadyVehicle();
    RamData.TP_target_point[0] = 2;
    RamData.TP_target_point[1] = 1;
    RamData.TP_target_point[2] = 1;
    g_normal_moves = 1;
    assert(ExecuteMovePlan(1, &plan, 0, NULL) == LOCAL_TASK_EXEC_SUCCESS);
}

/* 联动任务交接时旧扫码与上一终点不同，不能覆盖内部位置或下发新任务。 */
static void TestLinkedHandoffWaitsForExpectedScan(void)
{
    LocalTaskVehicleSnapshot snapshot;
    LocalTaskPoint expected = {3,1,1};
    ResetReadyVehicle();
    RamData.TP_target_point[0] = 3;
    RamData.TP_target_point[1] = 1;
    RamData.TP_target_point[2] = 1;
    g_fake_scan.scan_flag = 1;
    g_fake_scan.x = 2; g_fake_scan.y = 1; g_fake_scan.z = 1;
    g_stop_after_reads = 3;
    assert(!WaitForVehicleReady(&snapshot, &expected));
    assert(RamData.TP_target_point[0] == 3);
    ResetReadyVehicle();
    g_fake_scan.scan_flag = 1;
    g_fake_scan.x = 3; g_fake_scan.y = 1; g_fake_scan.z = 1;
    assert(WaitForVehicleReady(&snapshot, &expected));
    assert(snapshot.position.x == 3);
}

/* 连续任务：非转弯板1/1/1没有终点码，途经2/1/1的旧码不能改写已到位的位置。 */
static void TestNonJunctionHandoffKeepsMotorPosition(void)
{
    LocalTaskVehicleSnapshot snapshot;
    LocalTaskPoint expected = {1,1,1};
    ResetReadyVehicle();
    RamData.TP_target_point[0] = 1;
    RamData.TP_target_point[1] = 1;
    RamData.TP_target_point[2] = 1;
    RamData.taskResult = 0;
    g_fake_scan.scan_flag = 1;
    g_fake_scan.x = 2; g_fake_scan.y = 1; g_fake_scan.z = 1;
    g_confirmed_nonjunction_handoff.point = expected;
    g_confirmed_nonjunction_handoff.action_generation = LocalExecution_Generation();
    g_confirmed_nonjunction_handoff.valid = 1;
    assert(LocalTaskPlanner_WaitUntilReady());
    assert(RamData.TP_target_point[0] == 1);
    assert(WaitForVehicleReady(&snapshot, &expected));
    assert(snapshot.position.x == 1 && g_confirmed_nonjunction_handoff.valid);
}

static void TestScopedTasksAndCommitFailure(void)
{
    const char* tasks="build/test/local_queue_integration.csv";
    const char* map="build/test/local_queue_integration_map.csv";
    LocalTaskList list = {0};
    LocalTaskInput queue_items[3] = {0};
    char error[256];
    ResetReadyVehicle();
    g_normal_moves=g_commit_ok=1;
    g_condition_map_path=map;
    WriteConditionMap(map,2,0);
    g_fake_scan.scan_flag=1; g_fake_scan.x=2; g_fake_scan.y=3; g_fake_scan.z=1;
    strcpy(queue_items[0].task_id,"old"); queue_items[0].pickup=(LocalTaskPoint){2,3,1};
    queue_items[0].dropoff=(LocalTaskPoint){3,3,1}; queue_items[0].task_status=LOCAL_TASK_STATUS_COMPLETED;
    strcpy(queue_items[1].task_id,"T1"); queue_items[1].pickup=(LocalTaskPoint){2,3,1};
    queue_items[1].dropoff=(LocalTaskPoint){3,3,1}; queue_items[1].task_status=LOCAL_TASK_STATUS_PENDING;
    strcpy(queue_items[2].task_id,"T2"); queue_items[2].pickup=(LocalTaskPoint){3,3,1};
    queue_items[2].dropoff=(LocalTaskPoint){2,3,1}; queue_items[2].task_status=LOCAL_TASK_STATUS_PENDING;
    list.items=queue_items; list.count=3; PopulateTestTaskRows(&list);
    assert(WriteTaskListAtomic(tasks,&list)); free(list.rows); memset(&list,0,sizeof(list));
    // 不允许跳过前面的待办，也不能用空任务号或不存在的任务号启动。
    assert(LocalTaskPlanner_RunTaskOnce(tasks, map, "T2") == -1);
    assert(LocalTaskPlanner_RunTaskOnce(tasks, map, "missing") == -1);
    assert(LocalTaskPlanner_RunTaskOnce(tasks, map, NULL) == -1);
    assert(LocalTaskPlanner_RunTaskOnce(tasks, map, "") == -1);
    assert(g_load_dispatches == 0 && g_move_dispatches == 0);
    assert(ReadTaskList(tasks, &list, error, sizeof(error)));
    assert(list.items[1].task_status == LOCAL_TASK_STATUS_PENDING);
    assert(list.items[2].task_status == LOCAL_TASK_STATUS_PENDING);
    FreeTaskList(&list);
    assert(LocalTaskPlanner_RunTaskOnce(tasks, map, "T1") == 0);
    // 一次只执行当前主任务；下一条必须交回SKU编排重新选择。
    assert(g_load_dispatches == 2 && g_move_dispatches == 1);
    assert(ReadTaskList(tasks, &list, error, sizeof(error)));
    assert(list.items[1].task_status == LOCAL_TASK_STATUS_COMPLETED);
    assert(list.items[2].task_status == LOCAL_TASK_STATUS_PENDING);
    FreeTaskList(&list);
    // 重复调用已完成任务不应继续执行后面的待办。
    assert(LocalTaskPlanner_RunTaskOnce(tasks, map, "T1") == 0);
    assert(g_load_dispatches == 2 && g_move_dispatches == 1);
    assert(LocalTaskPlanner_RunTaskOnce(tasks, map, "T2") == 0);
    assert(g_load_dispatches==4 && g_move_dispatches==2);
    assert(RamData.hasrack==0 && RamData.TP_target_point[0]==2);
    g_fake_scan.x = 3; /* 模拟非转弯板终点处仍保留上一定位板的码。 */
    assert(LocalTaskPlanner_WaitUntilReady());
    assert(RamData.TP_target_point[0] == 2);
    assert(g_pickup_state==2 && g_dropoff_state==0);
    assert(ReadTaskList(tasks,&list,error,sizeof(error)));
    for (size_t i=0;i<list.count;++i) assert(list.items[i].task_status==LOCAL_TASK_STATUS_COMPLETED);
    FreeTaskList(&list);
    remove(tasks); remove(map);
    ResetReadyVehicle();
    LocalTaskPlan plan={0};
    plan.input.pickup=(LocalTaskPoint){2,3,1};
    plan.input.dropoff=(LocalTaskPoint){3,3,1};
    strcpy(plan.input.task_id,"direct-fail");
    plan.input.task_status=LOCAL_TASK_STATUS_RUNNING;
    RamData.TP_target_point[0]=2; RamData.TP_target_point[1]=3; RamData.TP_target_point[2]=1;
    { LocalTaskList direct={&plan.input,1,0,0}; PopulateTestTaskRows(&direct);
      assert(WriteTaskListAtomic(tasks,&direct));
      assert(ExecuteLocalTask(tasks,"unused",&direct,&plan,0)==LOCAL_TASK_EXEC_FAILED);
      free(direct.rows); }
    assert(g_load_dispatches==1 && g_move_dispatches==0 && RamData.hasrack==1);
    ResetReadyVehicle();
    memset(&plan,0,sizeof(plan));
    plan.input.pickup=plan.input.dropoff=(LocalTaskPoint){2,3,1};
    strcpy(plan.input.task_id,"direct-ok");
    plan.input.task_status=LOCAL_TASK_STATUS_RUNNING;
    RamData.TP_target_point[0]=2; RamData.TP_target_point[1]=3; RamData.TP_target_point[2]=1;
    g_commit_ok=1;
    { LocalTaskList direct={&plan.input,1,0,0}; PopulateTestTaskRows(&direct);
      assert(WriteTaskListAtomic(tasks,&direct));
      assert(ExecuteLocalTask(tasks,"unused",&direct,&plan,0)==LOCAL_TASK_EXEC_SUCCESS);
      free(direct.rows); }
    assert(g_load_dispatches==2 && g_move_dispatches==0 && RamData.hasrack==0);
    assert(g_pickup_state==2);
}

/* 出库四行沿用同一物理动作链，规划器必须接受且拒绝混入入库类型。 */
static void TestOutboundTaskRows(void)
{
    const char* path = "build/test/local_outbound_task_rows.csv";
    LocalTaskInput input = {0};
    LocalTaskList list = {0};
    char error[256] = {0};
    strcpy(input.task_id, "OUT000001");
    input.pickup = (LocalTaskPoint){3,1,1};
    input.dropoff = (LocalTaskPoint){1,1,1};
    list.items = &input;
    list.count = 1;
    PopulateTestTaskRows(&list);
    for (size_t index = 0; index < 4; ++index)
        strcpy(list.rows[index].task_type, "出库");
    assert(WriteTaskListAtomic(path, &list));
    free(list.rows);
    memset(&list, 0, sizeof(list));
    assert(ReadTaskList(path, &list, error, sizeof(error)));
    assert(list.count == 1 && list.items[0].pickup.x == 3 &&
           list.items[0].dropoff.x == 1);
    strcpy(list.rows[2].task_type, "入库");
    assert(WriteTaskListAtomic(path, &list));
    FreeTaskList(&list);
    assert(!ReadTaskList(path, &list, error, sizeof(error)));
    remove(path);
}

/* 同一主任务号出现两组四行会导致身份不唯一，必须在下发前拒绝。 */
static void TestDuplicateParentTaskRejected(void)
{
    const char* path = "build/test/local_duplicate_parent.csv";
    LocalTaskInput tasks[2] = {0};
    LocalTaskList list = {0};

    ResetReadyVehicle();
    for (size_t index = 0; index < 2; ++index)
    {
        strcpy(tasks[index].task_id, "IN000001");
        tasks[index].pickup = (LocalTaskPoint){2,3,1};
        tasks[index].dropoff = (LocalTaskPoint){3,3,1};
    }
    list.items = tasks;
    list.count = 2;
    PopulateTestTaskRows(&list);
    assert(WriteTaskListAtomic(path, &list));
    free(list.rows);
    assert(LocalTaskPlanner_RunTaskOnce(path, "unused", "IN000001") == -1);
    assert(g_load_dispatches == 0 && g_move_dispatches == 0 && g_scan_reads == 0);
    remove(path);
}

/* 压缩路径只有两个端点，中间通行点在规划后变为有货，也不得下发。 */
static void TestLoadedCompressedSegmentGuard(void)
{
    RecoveryPathPoint points[2] = {{1,1,1,0}, {5,1,1,0}};
    RecoveryPlanResult plan = {.waypoints = points, .waypoint_count = 2};
    for (int scenario = 0; scenario < 6; ++scenario)
    {
        ResetReadyVehicle();
        g_segment_fixture = g_normal_moves = 1;
        g_segment_middle_state = scenario == 0 || scenario == 5 ? 2 : 0;
        g_segment_missing = scenario == 1;
        g_segment_bad_binding = scenario == 2;
        g_position_reload_ok = scenario != 3;
        RamData.hasrack = scenario == 5 ? 0 : 1;
        RamData.TP_target_point[0] = RamData.TP_target_point[1] =
            RamData.TP_target_point[2] = 1;
        assert(ExecuteMovePlan(1, &plan, RamData.hasrack, NULL) ==
               (scenario >= 4 ? LOCAL_TASK_EXEC_SUCCESS : LOCAL_TASK_EXEC_FAILED));
        assert(g_move_dispatches == (scenario >= 4 ? 1 : 0));
    }
}

static void TestReservedDropoffPolicy(void)
{
    const char* path = "build/test/local_reserved_dropoff.csv";
    char error[256];
    for (int x = 1; x <= 3; x += 2)
    {
        LocalTaskInput input = {0};
        LocalTaskList written = {.items = &input, .count = 1}, parsed = {0};
        ResetReadyVehicle();
        strcpy(input.task_id, "IN_RESERVED");
        input.pickup = (LocalTaskPoint){5,1,1};
        input.dropoff = (LocalTaskPoint){x,1,1};
        PopulateTestTaskRows(&written);
        assert(WriteTaskListAtomic(path, &written));
        assert(!ReadTaskList(path, &parsed, error, sizeof(error)));
        assert(ExecuteLoadAction(4, &input, &input.dropoff,
                                 LOCAL_LOAD_DROPOFF, 0) == LOCAL_TASK_EXEC_FAILED);
        assert(g_load_dispatches == 0);
        /* 完成历史可读取；但活动任务禁止向非储位/入库交接点放货。 */
        for (size_t i = 0; i < 4; ++i)
            written.rows[i].task_status = LOCAL_TASK_STATUS_COMPLETED;
        assert(WriteTaskListAtomic(path, &written));
        assert(ReadTaskList(path, &parsed, error, sizeof(error)));
        FreeTaskList(&parsed);
        free(written.rows);
    }
    remove(path);
}

int main(void)
{
    TestReservedDropoffPolicy();
    TestLoadedCompressedSegmentGuard();
    TestTaskStatusTextMapping();
    TestTaskStatusWritesChinese();
    TestMoveFaultFailsImmediatelyWithoutRecoveryWait();
    TestOccupiedDropoffFailsImmediatelyWithoutDispatch();
    TestPickupFailureFailsImmediatelyWithoutRetry();
    TestPreflightBlockedMarksTaskFailedImmediately();
    TestStopRequestedReturnsStoppedOnException();
    TestPickupMissingWithOtherErrorPausesTask();
    TestPositionReloadFailureRejectsLoadDispatch();
    TestMoveLoadMismatchRequestsAbort();
    TestMoveArrivalAtNonJunctionIgnoresOldScan();
    TestMoveArrivalRequiresFreshMatchingScan();
    TestLinkedHandoffWaitsForExpectedScan();
    TestNonJunctionHandoffKeepsMotorPosition();
    TestScopedTasksAndCommitFailure();
    TestDuplicateParentTaskRejected();
    TestOutboundTaskRows();
    puts("local_task_pause_wait_test: PASS");
    return 0;
}
