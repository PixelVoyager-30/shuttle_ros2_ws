/**
 * @file local_task_planner.c
 * @brief 本地任务规划与四阶段执行模块
 *
 * 负责本地任务队列读取、四阶段规划执行（前往取货、取货、前往放货、放货）与异常失败收尾；
 * 遇车辆故障、货位阻塞或扫码冲突时立即记录异常信息并将任务标为失败退出，
 * 不挂起等待网页人工恢复，也不负责车辆本体清错或模式切换。
 */

#include "local_task_planner.h"
#include "local_storage_policy.h"

#include <limits.h>
#include <pthread.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

// 部分严格 C11/旧 libc 头文件不会暴露 POSIX fileno/fsync 原型
extern int fileno(FILE* stream);
extern int fsync(int fd);
#define LOCAL_TASK_FILENO(fp) fileno(fp)
#define LOCAL_TASK_FSYNC(fd) fsync(fd)
#define LOCAL_TASK_RENAME(from, to) rename((from), (to))

#include "local_move.h"
#include "local_execution.h"
#include "local_task_resume.h"
#include "recovery_planner.h"
#include "position_data_store.h"
#include "task_mode.h"
#include "../common/csv_utils.h"
#include "../common/fleet_state_reporter.h"
#include "../common/log.h"
#include "../common/time_utils.h"
#include "../common/typestr.h"

#define LOCAL_TASK_LINE_MAX 768
#define LOCAL_TASK_ID_MAX 64
// task_data.csv固定12列；点位地图CSV接受5～8列，兼容RSSI、托盘号与location。
#define LOCAL_TASK_FIELD_COUNT 12
#define MAP_REQUIRED_FIELD_COUNT 5
#define MAP_MAX_FIELD_COUNT 8
// 等待车辆就绪的轮询周期。
#define LOCAL_TASK_READY_WAIT_MS 200
// 执行阶段的轮询周期，与主线程50ms控制循环保持同一量级。
#define LOCAL_TASK_EXEC_TICK_MS 50
// 单个动作从下发到完成的最长等待时间，超时后放弃整条任务。
#define LOCAL_TASK_ACTION_TIMEOUT_MS 120000
// 电机报到点后等待目标点的新扫码；超时只暂停任务，绝不凭目标坐标放货或接下一单。
#define LOCAL_TASK_ARRIVAL_SCAN_WAIT_MS 3000

// 任务文件中的持久化状态；执行中或失败状态必须人工核对后重置。
enum
{
    LOCAL_TASK_STATUS_PENDING = 0,
    LOCAL_TASK_STATUS_RUNNING = 1,
    LOCAL_TASK_STATUS_COMPLETED = 2,
    LOCAL_TASK_STATUS_FAILED = 3
};

typedef enum
{
    LOCAL_TASK_EXEC_SUCCESS = 0,
    LOCAL_TASK_EXEC_PAUSED,
    LOCAL_TASK_EXEC_SCAN_MISMATCH,
    LOCAL_TASK_EXEC_BLOCKED,
    LOCAL_TASK_EXEC_FAILED,
    LOCAL_TASK_EXEC_STOPPED
} LocalTaskExecResult;

typedef enum
{
    LOCAL_TASK_PLAN_FAILED = -1,
    LOCAL_TASK_PLAN_SUCCESS = 0,
    LOCAL_TASK_PLAN_BLOCKED = 1
} LocalTaskPlanResult;

typedef enum
{
    LOCAL_TASK_CONDITION_PREFLIGHT = 0,
    LOCAL_TASK_CONDITION_PICKUP,
    LOCAL_TASK_CONDITION_DROPOFF
} LocalTaskCondition;

typedef enum
{
    LOCAL_TASK_PHASE_MOVE_TO_PICKUP = 0,
    LOCAL_TASK_PHASE_PICKUP,
    LOCAL_TASK_PHASE_COMMIT_PICKUP,
    LOCAL_TASK_PHASE_MOVE_TO_DROPOFF,
    LOCAL_TASK_PHASE_DROPOFF,
    LOCAL_TASK_PHASE_COMMIT_DROPOFF,
    LOCAL_TASK_PHASE_DONE
} LocalTaskPhase;

// 规划/执行线程通过该标志退出等待并停止后续下发；不主动取消已下发的电机动作。
static volatile sig_atomic_t g_local_task_stop_requested = 0;
// 最近一次任务异常信息由规划线程写入，外部线程通过同一把锁安全读取；
// g_local_task_recovery_generation 为每次异常自增的编号，用来区分不同次失败记录。
static pthread_mutex_t g_local_task_recovery_mutex = PTHREAD_MUTEX_INITIALIZER;
static uint32_t g_local_task_recovery_generation = 0;
static LocalTaskRecoveryState g_local_task_recovery_status =
    LOCAL_TASK_RECOVERY_IDLE;
static LocalTaskExceptionSnapshot g_local_task_exception = {0};

// 本地任务使用的逻辑点位坐标，与点位地图中的“x/y/z”编码一一对应。
typedef struct
{
    int x;
    int y;
    int z;
} LocalTaskPoint;

// 仅进程内最近一次已完成任务的非转弯板终点可用于连续任务交接。
static struct
{
    int valid;
    LocalTaskPoint point;
    uint64_t action_generation;
} g_confirmed_nonjunction_handoff = {0};

// 规划开始前一次性读取的车辆状态，保证各字段来自同一时刻。
// position取自RamData.TP_target_point，不是扫码器的实时值。
typedef struct
{
    LocalTaskPoint position;
    int hasrack;              // RamData.hasrack，表示已经确认的车辆载货状态
    int run_begin;            // 车辆动作状态，order_stop表示已停车
    int run_mode;             // 0手动 1自动，本地任务只在自动模式下执行
    int web_mode;             // 网页模式，异常时会先降为0，恢复必须重新切为1
    int err_total;            // 故障汇总，非0时禁止下发
    int run_all_map;          // 网页地图遍历中，非0时禁止下发
    int task_result;          // 0成功 1已受理 其他为错误码
    unsigned char err_state[6]; // 故障位图前6字节，对应1~48号故障
    int pallet_sensor_state;  // 取货时托盘光电状态
    int jack_dir;             // 顶升稳定位置：1横行、2空车直行、3载货顶起
    int front_thing;          // 前托盘光电，读取失败时为-1
    int back_thing;           // 后托盘光电，读取失败时为-1
    uint64_t action_generation;
} LocalTaskVehicleSnapshot;

// 从任务CSV解析出的单条主任务（IN/OUT 为四阶段取放货，MOV 为两阶段空车 AB 移动）。
typedef struct
{
    char task_id[LOCAL_TASK_ID_MAX];
    char pallet_id[LOCAL_TASK_ID_MAX];
    int initial_hasrack;      // 任务开始时车辆是否已载货，只允许0或1
    int is_move_only;         // 1表示 MOV 空车移动（仅执行 2 段空车 MOVE，不取放货）
    LocalTaskPoint pickup;    // 起点A（IN/OUT为取货点，MOV为空车移动起点）
    LocalTaskPoint dropoff;   // 终点B（IN/OUT为放货点，MOV为空车移动终点）
    int task_status;          // 内部枚举；CSV中持久化为未完成/执行中/已完成/失败
    size_t row_start;         // 该主任务在task_data.csv中的首个子任务行
    size_t row_count;         // 该主任务占用的子任务行数（MOV=2，IN/OUT=4）
} LocalTaskInput;

// task_data.csv原始子任务行；四行聚合为一次完整取放货循环。
typedef struct
{
    char task_id[LOCAL_TASK_ID_MAX];
    char parent_task_id[LOCAL_TASK_ID_MAX];
    char pallet_id[LOCAL_TASK_ID_MAX];
    char device[LOCAL_TASK_ID_MAX];
    char task_type[LOCAL_TASK_ID_MAX];
    char task_category[LOCAL_TASK_ID_MAX];
    int sequence_no;
    char start_point[24];
    char target_point[24];
    int task_status;
    int retry_count;
    char error_code[LOCAL_TASK_ID_MAX];
} LocalTaskBusinessRow;

// CSV使用中文状态，内部仍使用稳定的整数枚举；读取时兼容旧版0~3。
static const char* TaskStatusText(int status)
{
    switch (status)
    {
        case LOCAL_TASK_STATUS_PENDING:
            return "未完成";
        case LOCAL_TASK_STATUS_RUNNING:
            return "执行中";
        case LOCAL_TASK_STATUS_COMPLETED:
            return "已完成";
        case LOCAL_TASK_STATUS_FAILED:
            return "失败";
        default:
            return NULL;
    }
}

static int ParseTaskStatus(const char* value, int* status)
{
    int legacy_status;

    if (!value || !status)
        return 0;
    if (strcmp(value, "未完成") == 0)
        *status = LOCAL_TASK_STATUS_PENDING;
    else if (strcmp(value, "执行中") == 0)
        *status = LOCAL_TASK_STATUS_RUNNING;
    else if (strcmp(value, "已完成") == 0)
        *status = LOCAL_TASK_STATUS_COMPLETED;
    else if (strcmp(value, "失败") == 0)
        *status = LOCAL_TASK_STATUS_FAILED;
    else
    {
        if (!CsvParseInt(value, &legacy_status) ||
            legacy_status < LOCAL_TASK_STATUS_PENDING ||
            legacy_status > LOCAL_TASK_STATUS_FAILED)
            return 0;
        *status = legacy_status;
    }
    return 1;
}

// 单任务拥有两段MOVE规划结果，执行结束后统一由FreeLocalTaskPlan释放。
// initial_hasrack为1时只使用to_dropoff。
typedef struct
{
    LocalTaskInput input;
    RecoveryPlanResult to_pickup;   // 当前位置 -> A，空车运行
    RecoveryPlanResult to_dropoff;  // A（或当前位置）-> B，载货运行
    int pickup_junction;            // A点是否转弯板
    int dropoff_junction;           // B点是否转弯板
} LocalTaskPlan;

typedef struct LocalTaskListTag LocalTaskList;

typedef struct
{
    size_t task_index;
    LocalTaskPhase phase;
    LocalTaskPoint target;
    LocalTaskPoint scan_expected; // 多段路径中发生扫码冲突的具体段终点
    LocalTaskInput* active_task;
    LocalTaskExceptionReason pending_reason;
} LocalTaskExecutionContext;

LocalTaskRecoveryState LocalTaskPlanner_GetRecoveryStatus(void)
{
    LocalTaskRecoveryState status;

    pthread_mutex_lock(&g_local_task_recovery_mutex);
    status = g_local_task_recovery_status;
    pthread_mutex_unlock(&g_local_task_recovery_mutex);
    return status;
}

void LocalTaskPlanner_GetExceptionSnapshot(LocalTaskExceptionSnapshot* snapshot)
{
    if (!snapshot)
        return;
    pthread_mutex_lock(&g_local_task_recovery_mutex);
    *snapshot = g_local_task_exception;
    pthread_mutex_unlock(&g_local_task_recovery_mutex);
}

static void SetRecoveryStatus(LocalTaskRecoveryState status)
{
    pthread_mutex_lock(&g_local_task_recovery_mutex);
    g_local_task_recovery_status = status;
    g_local_task_exception.state = status;
    if (status == LOCAL_TASK_RECOVERY_IDLE)
    {
        g_local_task_exception.phase = LOCAL_TASK_BUSINESS_NONE;
        g_local_task_exception.reason = LOCAL_TASK_EXCEPTION_NONE;
        g_local_task_exception.validation = LOCAL_TASK_VALIDATION_NONE;
        g_local_task_exception.resumable = 0;
        g_local_task_exception.task_id[0] = '\0';
    }
    else if (status == LOCAL_TASK_RECOVERY_VALIDATION_FAILED)
        g_local_task_exception.resumable = 0;
    pthread_mutex_unlock(&g_local_task_recovery_mutex);
}

static LocalTaskBusinessPhase BusinessPhaseFromInternal(LocalTaskPhase phase)
{
    switch (phase)
    {
        case LOCAL_TASK_PHASE_MOVE_TO_PICKUP:
            return LOCAL_TASK_BUSINESS_MOVE_TO_PICKUP;
        case LOCAL_TASK_PHASE_PICKUP:
        case LOCAL_TASK_PHASE_COMMIT_PICKUP:
            return LOCAL_TASK_BUSINESS_PICKUP;
        case LOCAL_TASK_PHASE_MOVE_TO_DROPOFF:
            return LOCAL_TASK_BUSINESS_MOVE_TO_DROPOFF;
        case LOCAL_TASK_PHASE_DROPOFF:
        case LOCAL_TASK_PHASE_COMMIT_DROPOFF:
            return LOCAL_TASK_BUSINESS_DROPOFF;
        default:
            return LOCAL_TASK_BUSINESS_NONE;
    }
}

static void PublishTerminalTaskException(LocalTaskExecutionContext* context,
                                         LocalTaskExceptionReason reason,
                                         LocalTaskValidationResult validation)
{
    pthread_mutex_lock(&g_local_task_recovery_mutex);
    ++g_local_task_recovery_generation;
    if (g_local_task_recovery_generation == 0)
        ++g_local_task_recovery_generation;
    memset(&g_local_task_exception, 0, sizeof(g_local_task_exception));
    g_local_task_recovery_status = LOCAL_TASK_RECOVERY_VALIDATION_FAILED;
    g_local_task_exception.state = LOCAL_TASK_RECOVERY_VALIDATION_FAILED;
    g_local_task_exception.phase = context ? BusinessPhaseFromInternal(context->phase) :
        LOCAL_TASK_BUSINESS_NONE;
    g_local_task_exception.reason = reason;
    g_local_task_exception.validation = validation;
    g_local_task_exception.exception_generation = g_local_task_recovery_generation;
    g_local_task_exception.task_index = context ? (unsigned int)context->task_index : 0;
    g_local_task_exception.resumable = 0;
    if (context && context->active_task)
    {
        strncpy(g_local_task_exception.task_id, context->active_task->task_id,
                sizeof(g_local_task_exception.task_id) - 1);
        g_local_task_exception.task_id[sizeof(g_local_task_exception.task_id) - 1] = '\0';
    }
    pthread_mutex_unlock(&g_local_task_recovery_mutex);
}

// 启动时从任务CSV完整解析出的顺序任务列表。
struct LocalTaskListTag
{
    LocalTaskInput* items;
    size_t count;
    LocalTaskBusinessRow* rows;
    size_t row_count;
};

// 判断两个非空逻辑点位的x、y、z坐标是否完全一致。
static int PointsEqual(const LocalTaskPoint* left, const LocalTaskPoint* right)
{
    return left && right &&
           left->x == right->x &&
           left->y == right->y &&
           left->z == right->z;
}

// 校验单个协议坐标；HDRecMod坐标占一个字节，有效范围为1~255。
static int CoordinateValid(int value)
{
    return value > 0 && value <= UCHAR_MAX;
}

static int CopyTaskField(char* destination, size_t size, const char* source)
{
    int written;
    if (!destination || size == 0 || !source)
        return 0;
    written = snprintf(destination, size, "%s", source);
    return written >= 0 && (size_t)written < size;
}

static int ParseTaskPoint(const char* value, LocalTaskPoint* point)
{
    char tail;
    return value && point &&
           sscanf(value, "%d/%d/%d%c", &point->x, &point->y, &point->z, &tail) == 3 &&
           CoordinateValid(point->x) && CoordinateValid(point->y) &&
           CoordinateValid(point->z);
}

// 解析task_data.csv中的一行子任务；主任务结构在四行全部读完后再校验。
static int ParseTaskRow(char* line, LocalTaskBusinessRow* row)
{
    char* fields[LOCAL_TASK_FIELD_COUNT + 1] = {0};
    int field_count;

    if (!line || !row)
        return 0;
    field_count = CsvSplitLine(line, fields, LOCAL_TASK_FIELD_COUNT + 1);
    if (field_count != LOCAL_TASK_FIELD_COUNT || !fields[0][0] ||
        !fields[1][0] || !fields[2][0] ||
        !CsvParseInt(fields[6], &row->sequence_no) ||
        !ParseTaskStatus(fields[9], &row->task_status) ||
        !CsvParseInt(fields[10], &row->retry_count) || row->retry_count < 0)
        return 0;
    return CopyTaskField(row->task_id, sizeof(row->task_id), fields[0]) &&
           CopyTaskField(row->parent_task_id, sizeof(row->parent_task_id), fields[1]) &&
           CopyTaskField(row->pallet_id, sizeof(row->pallet_id), fields[2]) &&
           CopyTaskField(row->device, sizeof(row->device), fields[3]) &&
           CopyTaskField(row->task_type, sizeof(row->task_type), fields[4]) &&
           CopyTaskField(row->task_category, sizeof(row->task_category), fields[5]) &&
           CopyTaskField(row->start_point, sizeof(row->start_point), fields[7]) &&
           CopyTaskField(row->target_point, sizeof(row->target_point), fields[8]) &&
           CopyTaskField(row->error_code, sizeof(row->error_code), fields[11]);
}

// 释放任务列表；本函数只释放任务输入，不处理各任务的路径规划结果。
static void FreeTaskList(LocalTaskList* list)
{
    if (!list)
        return;
    free(list->items);
    free(list->rows);
    list->items = NULL;
    list->rows = NULL;
    list->count = 0;
    list->row_count = 0;
}

// 一次性读取并校验任务CSV中的全部非空任务行。
// 表头必须与expected_header完全一致，空行跳过。
// 成功返回1并由调用方负责FreeTaskList；任一行非法时整份文件读取失败。
static int ReadTaskList(const char* task_file, LocalTaskList* list,
                        char* error, size_t error_size)
{
    static const char expected_header[] =
        "task_id,parent_task_id,pallet_id,device,task_type,task_category,"
        "sequence_no,start_point,target_point,status,retry_count,error_code";
    FILE* input;
    char line[LOCAL_TASK_LINE_MAX];
    size_t capacity = 0;
    int line_no = 1;

    if (!task_file || !*task_file || !list)
    {
        snprintf(error, error_size, "任务文件参数非法");
        return 0;
    }
    memset(list, 0, sizeof(*list));
    input = fopen(task_file, "r");
    if (!input)
    {
        snprintf(error, error_size, "无法打开任务文件: %s", task_file);
        return 0;
    }
    if (!fgets(line, sizeof(line), input))
    {
        snprintf(error, error_size, "任务文件为空");
        fclose(input);
        return 0;
    }
    line[strcspn(line, "\r\n")] = '\0';
    if (strcmp(line, expected_header) != 0)
    {
        snprintf(error, error_size, "任务文件表头不匹配");
        fclose(input);
        return 0;
    }

    // 循环读取任务
    while (fgets(line, sizeof(line), input))
    {
        LocalTaskBusinessRow parsed_row;

        ++line_no;
        // 一行超过缓冲区时fgets会截断，继续解析会得到错误的字段，直接判失败。
        if (!strchr(line, '\n') && !feof(input))
        {
            snprintf(error, error_size, "任务文件第%d行过长", line_no);
            fclose(input);
            FreeTaskList(list);
            return 0;
        }
        line[strcspn(line, "\r\n")] = '\0';
        if (!line[0])
            continue;
        memset(&parsed_row, 0, sizeof(parsed_row));

        if (!ParseTaskRow(line, &parsed_row))
        {
            snprintf(error, error_size, "任务文件第%d行格式或取值非法", line_no);
            fclose(input);
            FreeTaskList(list);
            return 0;
        }

        if (list->row_count == capacity)
        {
            // 容量按2倍增长，同时防止size_t溢出和乘法溢出。
            size_t new_capacity = capacity == 0 ? 4 : capacity * 2;
            LocalTaskBusinessRow* new_rows;

            if (new_capacity < capacity ||
                new_capacity > ((size_t)-1) / sizeof(*new_rows))
            {
                snprintf(error, error_size, "任务数量过多");
                fclose(input);
                FreeTaskList(list);
                return 0;
            }
            new_rows = (LocalTaskBusinessRow*)realloc(
                list->rows, new_capacity * sizeof(*new_rows));
            if (!new_rows)
            {
                snprintf(error, error_size, "任务列表内存分配失败");
                fclose(input);
                FreeTaskList(list);
                return 0;
            }
            list->rows = new_rows;
            capacity = new_capacity;
        }
        list->rows[list->row_count++] = parsed_row;
    }
    if (ferror(input))
    {
        snprintf(error, error_size, "读取任务文件失败");
        fclose(input);
        FreeTaskList(list);
        return 0;
    }
    fclose(input);
    if (list->row_count < 2)
    {
        snprintf(error, error_size, "任务文件没有有效任务");
        FreeTaskList(list);
        return 0;
    }

    // Step 2：按主任务成组聚合子任务（MOV 为 2 行空车移动，IN/OUT 为 4 行取放货循环）。
    list->items = (LocalTaskInput*)calloc(list->row_count / 2, sizeof(*list->items));
    if (!list->items)
    {
        snprintf(error, error_size, "任务列表内存分配失败");
        FreeTaskList(list);
        return 0;
    }
    for (size_t cursor = 0; cursor < list->row_count; )
    {
        LocalTaskBusinessRow* rows = &list->rows[cursor];
        LocalTaskInput* task = &list->items[list->count];
        int is_move = LocalStorage_IsMoveOnlyTask(rows[0].parent_task_id);
        size_t group_rows = is_move ? 2 : 4;
        int prefix_completed = 0;
        int active_status = LOCAL_TASK_STATUS_PENDING;
        static const char* categories[4] = {"移动", "取货", "移动", "放货"};
        const char* expected_type;

        if (cursor + group_rows > list->row_count)
            goto invalid_group;

        task->initial_hasrack = 0;
        task->is_move_only = is_move;
        task->row_start = cursor;
        task->row_count = group_rows;
        if (!CopyTaskField(task->task_id, sizeof(task->task_id), rows[0].parent_task_id) ||
            !CopyTaskField(task->pallet_id, sizeof(task->pallet_id), rows[0].pallet_id) ||
            !ParseTaskPoint(rows[0].target_point, &task->pickup) ||
            !ParseTaskPoint(rows[is_move ? 1 : 2].target_point, &task->dropoff))
            goto invalid_group;

        // 任务号前缀决定业务类型并防止恢复时混用：MOV=移动(2行)，OUT=出库(4行)，其余=入库(4行)。
        expected_type = is_move ? "移动" : (strncmp(task->task_id, "OUT", 3) == 0 ? "出库" : "入库");
        for (size_t child = 0; child < group_rows; ++child)
        {
            char expected_id[LOCAL_TASK_ID_MAX];
            const char* expected_cat = is_move ? "移动" : categories[child];
            if (snprintf(expected_id, sizeof(expected_id), "%s-%02lu", task->task_id,
                         (unsigned long)(child + 1)) >= (int)sizeof(expected_id) ||
                strcmp(rows[child].task_id, expected_id) != 0 ||
                strcmp(rows[child].parent_task_id, task->task_id) != 0 ||
                strcmp(rows[child].pallet_id, rows[0].pallet_id) != 0 ||
                strcmp(rows[child].device, "穿梭板") != 0 ||
                strcmp(rows[child].task_type, expected_type) != 0 ||
                strcmp(rows[child].task_category, expected_cat) != 0 ||
                rows[child].sequence_no != (int)child + 1)
                goto invalid_group;
        }
        {
            LocalTaskPoint point;
            if (is_move)
            {
                if (!ParseTaskPoint(rows[1].start_point, &point) ||
                    !PointsEqual(&point, &task->pickup) ||
                    !ParseTaskPoint(rows[1].target_point, &point) ||
                    !PointsEqual(&point, &task->dropoff))
                    goto invalid_group;
            }
            else
            {
                if (!ParseTaskPoint(rows[1].start_point, &point) ||
                    !PointsEqual(&point, &task->pickup) ||
                    !ParseTaskPoint(rows[1].target_point, &point) ||
                    !PointsEqual(&point, &task->pickup) ||
                    !ParseTaskPoint(rows[2].start_point, &point) ||
                    !PointsEqual(&point, &task->pickup) ||
                    !ParseTaskPoint(rows[3].start_point, &point) ||
                    !PointsEqual(&point, &task->dropoff) ||
                    !ParseTaskPoint(rows[3].target_point, &point) ||
                    !PointsEqual(&point, &task->dropoff))
                    goto invalid_group;
            }
        }
        while (prefix_completed < (int)group_rows &&
               rows[prefix_completed].task_status == LOCAL_TASK_STATUS_COMPLETED)
            ++prefix_completed;
        if (prefix_completed == (int)group_rows)
            active_status = LOCAL_TASK_STATUS_COMPLETED;
        else
        {
            active_status = rows[prefix_completed].task_status;
            if (active_status != LOCAL_TASK_STATUS_PENDING &&
                active_status != LOCAL_TASK_STATUS_RUNNING &&
                active_status != LOCAL_TASK_STATUS_FAILED)
                goto invalid_group;
            for (size_t child = (size_t)prefix_completed + 1; child < group_rows; ++child)
                if (rows[child].task_status != LOCAL_TASK_STATUS_PENDING)
                    goto invalid_group;
            if (active_status == LOCAL_TASK_STATUS_PENDING && prefix_completed != 0)
                goto invalid_group;
        }
        task->task_status = active_status;
        // 未完成入/出库任务检查交接点策略与点位库 location=1 约束；MOV 与历史已完成/失败流水不做储位限制。
        if (!is_move &&
            active_status != LOCAL_TASK_STATUS_COMPLETED &&
            active_status != LOCAL_TASK_STATUS_FAILED)
        {
            int loc = 1;
            if (!LocalStorage_CanDropByPolicy(task->task_id, task->dropoff.x,
                                              task->dropoff.y, task->dropoff.z) ||
                (PositionDataGetPointLocation((unsigned int)task->dropoff.x,
                                              (unsigned int)task->dropoff.y,
                                              (unsigned int)task->dropoff.z, &loc) &&
                 !LocalStorage_CanDrop(task->task_id, task->dropoff.x,
                                       task->dropoff.y, task->dropoff.z, loc)))
            {
                snprintf(error, error_size, "任务%s禁止在非货位或入库交接点存货",
                         task->task_id);
                FreeTaskList(list);
                return 0;
            }
        }
        cursor += group_rows;
        ++list->count;
        continue;

invalid_group:
        snprintf(error, error_size, "主任务%s的子任务结构或状态非法",
                 rows[0].parent_task_id);
        FreeTaskList(list);
        return 0;
    }
    return 1;
}

// 将任务列表先写入临时文件，再替换正式CSV。
// 返回1表示任务状态已经落盘，返回0时正式文件保持原内容。
static int WriteTaskListAtomic(const char* task_file, const LocalTaskList* list)
{
    char tmp_file[LOCAL_TASK_LINE_MAX];
    FILE* output;
    size_t index;
    int fd;

    if (!task_file || !*task_file || !list || !list->items || list->count == 0 ||
        !list->rows || list->row_count == 0)
        return 0;
    if (snprintf(tmp_file, sizeof(tmp_file), "%s.tmp", task_file) >=
        (int)sizeof(tmp_file))
        return 0;
    output = fopen(tmp_file, "w");
    if (!output)
        return 0;

    if (fprintf(output,
                "task_id,parent_task_id,pallet_id,device,task_type,task_category,"
                "sequence_no,start_point,target_point,status,retry_count,error_code\n") < 0)
        goto write_fail;
    for (index = 0; index < list->row_count; ++index)
    {
        const LocalTaskBusinessRow* row = &list->rows[index];
        const char* status_text = TaskStatusText(row->task_status);

        if (!status_text ||
            fprintf(output, "%s,%s,%s,%s,%s,%s,%d,%s,%s,%s,%d,%s\n",
                    row->task_id, row->parent_task_id, row->pallet_id,
                    row->device, row->task_type, row->task_category,
                    row->sequence_no, row->start_point, row->target_point,
                    status_text, row->retry_count, row->error_code) < 0)
            goto write_fail;
    }
    if (fflush(output) != 0)
        goto write_fail;
    fd = LOCAL_TASK_FILENO(output);
    if (fd < 0 || LOCAL_TASK_FSYNC(fd) != 0)
        goto write_fail;
    if (fclose(output) != 0)
    {
        remove(tmp_file);
        return 0;
    }
    if (LOCAL_TASK_RENAME(tmp_file, task_file) != 0)
    {
        remove(tmp_file);
        return 0;
    }
    return 1;

write_fail:
    fclose(output);
    remove(tmp_file);
    return 0;
}

// 条件更新一条任务的状态并写回CSV。
// 写盘失败时恢复内存旧值，避免内存状态与文件状态继续分叉。
static int UpdateTaskStatus(const char* task_file, LocalTaskList* list,
                            size_t task_index, int expected_status, int new_status)
{
    LocalTaskInput* task;
    LocalTaskBusinessRow* rows;
    int old_status[4];
    char old_error[4][LOCAL_TASK_ID_MAX];
    size_t child;
    size_t row_count;

    if (!list || task_index >= list->count)
        return 0;
    task = &list->items[task_index];
    row_count = task->row_count;
    if (!list->rows || row_count == 0 || row_count > 4 ||
        task->row_start + row_count > list->row_count ||
        task->task_status != expected_status)
        return 0;
    rows = &list->rows[task->row_start];
    for (child = 0; child < row_count; ++child)
    {
        old_status[child] = rows[child].task_status;
        memcpy(old_error[child], rows[child].error_code, LOCAL_TASK_ID_MAX);
    }
    // Step 1：把主任务状态转换为当前子任务的原子状态变化。
    if (expected_status == LOCAL_TASK_STATUS_PENDING &&
        new_status == LOCAL_TASK_STATUS_RUNNING)
        rows[0].task_status = LOCAL_TASK_STATUS_RUNNING;
    else if (expected_status == LOCAL_TASK_STATUS_RUNNING &&
             new_status == LOCAL_TASK_STATUS_FAILED)
    {
        for (child = 0; child < row_count; ++child)
            if (rows[child].task_status == LOCAL_TASK_STATUS_RUNNING)
            {
                rows[child].task_status = LOCAL_TASK_STATUS_FAILED;
                CopyTaskField(rows[child].error_code,
                              sizeof(rows[child].error_code), "EXEC_FAILED");
                break;
            }
        if (child == row_count)
            return 0;
    }
    else if (expected_status == LOCAL_TASK_STATUS_RUNNING &&
             new_status == LOCAL_TASK_STATUS_COMPLETED)
    {
        for (child = 0; child < row_count; ++child)
        {
            rows[child].task_status = LOCAL_TASK_STATUS_COMPLETED;
            rows[child].error_code[0] = '\0';
        }
    }
    else
        return 0;
    task->task_status = new_status;
    if (!WriteTaskListAtomic(task_file, list))
    {
        task->task_status = expected_status;
        for (child = 0; child < row_count; ++child)
        {
            rows[child].task_status = old_status[child];
            memcpy(rows[child].error_code, old_error[child], LOCAL_TASK_ID_MAX);
        }
        return 0;
    }
    LOG_INFO("[local_task] 任务状态已更新: task_id=%s, %s->%s",
             task->task_id, TaskStatusText(expected_status),
             TaskStatusText(new_status));
    return 1;
}

// 当前子任务完成后，原子推进到下一子任务执行中。
static int AdvanceTaskPhase(const char* task_file, LocalTaskList* list,
                            size_t task_index, size_t completed_child)
{
    LocalTaskInput* task;
    LocalTaskBusinessRow* rows;
    int old_current;
    int old_next;

    if (!list || task_index >= list->count)
        return 0;
    task = &list->items[task_index];
    if (!list->rows || task->row_count == 0 || task->row_count > 4 ||
        completed_child + 1 >= task->row_count ||
        task->row_start + task->row_count > list->row_count ||
        task->task_status != LOCAL_TASK_STATUS_RUNNING)
        return 0;
    rows = &list->rows[task->row_start];
    if (rows[completed_child].task_status != LOCAL_TASK_STATUS_RUNNING ||
        rows[completed_child + 1].task_status != LOCAL_TASK_STATUS_PENDING)
        return 0;
    old_current = rows[completed_child].task_status;
    old_next = rows[completed_child + 1].task_status;
    rows[completed_child].task_status = LOCAL_TASK_STATUS_COMPLETED;
    rows[completed_child + 1].task_status = LOCAL_TASK_STATUS_RUNNING;
    if (!WriteTaskListAtomic(task_file, list))
    {
        rows[completed_child].task_status = old_current;
        rows[completed_child + 1].task_status = old_next;
        return 0;
    }
    LOG_INFO("[local_task] 子任务阶段已推进: task_id=%s, child=%lu->%lu",
             task->task_id, (unsigned long)(completed_child + 1),
             (unsigned long)(completed_child + 2));
    return 1;
}

// 当前阶段明确从空车开始，因此全部待执行任务initial_hasrack必须为0。
// 人工核对开关收敛在 sku_data.csv：task_data.csv 中的历史失败任务仅作审计流水，
// 不阻塞新生成的任务；但当前目标任务本身为失败，或表内存在未收尾的执行中任务时仍拒绝执行。
static int ValidateTaskQueue(const LocalTaskList* list, const char* parent_task_id,
                             size_t* first_pending, char* error, size_t error_size)
{
    size_t index;
    int pending_seen = 0;

    if (!list || !first_pending)
        return 0;
    *first_pending = list->count;
    for (index = 0; index < list->count; ++index)
    {
        const LocalTaskInput* task = &list->items[index];
        for (size_t prior = 0; prior < index; ++prior) {
            if (strcmp(list->items[prior].task_id, task->task_id) == 0) {
                snprintf(error, error_size, "主任务号重复: %s", task->task_id);
                return 0;
            }
        }

        if (task->initial_hasrack != 0)
        {
            snprintf(error, error_size,
                     "当前阶段默认空车，任务%s的initial_hasrack必须为0",
                     task->task_id);
            return 0;
        }
        if (task->task_status == LOCAL_TASK_STATUS_RUNNING)
        {
            snprintf(error, error_size,
                     "任务%s状态为%s，需人工核对后处理才能继续执行",
                     task->task_id, TaskStatusText(task->task_status));
            return 0;
        }
        if (task->task_status == LOCAL_TASK_STATUS_FAILED)
        {
            if (parent_task_id && strcmp(task->task_id, parent_task_id) == 0)
            {
                snprintf(error, error_size,
                         "当前任务%s状态为失败，需人工核对并在SKU表重新下发",
                         task->task_id);
                return 0;
            }
            if (pending_seen)
            {
                snprintf(error, error_size,
                         "历史失败任务%s位于未完成任务之后，队列顺序非法",
                         task->task_id);
                return 0;
            }
            continue;
        }
        if (task->task_status == LOCAL_TASK_STATUS_PENDING)
        {
            if (!pending_seen)
            {
                *first_pending = index;
                pending_seen = 1;
            }
        }
        else if (pending_seen)
        {
            snprintf(error, error_size,
                     "任务%s已完成但位于未完成任务之后，队列顺序非法",
                     task->task_id);
            return 0;
        }
    }
    return 1;
}

// 严格解析地图中的“x/y/z”点位编码，尾部存在其他字符时返回0。
static int ParseMapPoint(const char* code, LocalTaskPoint* point)
{
    char tail;
    return code && point &&
           sscanf(code, "%d/%d/%d%c",
                  &point->x, &point->y, &point->z, &tail) == 3;
}

// 从本地点位CSV读取A、B的state、junction及B的location；本函数只校验文件，不修改货位状态。
// state允许0（空货位）、1（PES预约中）或2（有货），junction和location只允许0或1。
// A或B在地图中缺失或重复出现时返回0。
static int ReadTaskPointStates(const char* map_file,
                               const LocalTaskInput* task,
                               int* pickup_state, int* dropoff_state,
                               int* pickup_junction, int* dropoff_junction,
                               int* dropoff_location,
                               char* error, size_t error_size)
{
    static const char required_header[] =
        "xyz,distance_x,distance_y,state,junction";
    FILE* input;
    char line[LOCAL_TASK_LINE_MAX];
    int pickup_found = 0;
    int dropoff_found = 0;
    int line_no = 1;
    int expected_cols = 0;

    if (!map_file || !*map_file || !task || !pickup_state || !dropoff_state ||
        !pickup_junction || !dropoff_junction)
    {
        snprintf(error, error_size, "地图参数非法");
        return 0;
    }
    input = fopen(map_file, "r");
    if (!input)
    {
        snprintf(error, error_size, "无法打开点位地图: %s", map_file);
        return 0;
    }
    if (!fgets(line, sizeof(line), input))
    {
        snprintf(error, error_size, "点位地图为空");
        fclose(input);
        return 0;
    }
    if ((unsigned char)line[0] == 0xEF &&
        (unsigned char)line[1] == 0xBB &&
        (unsigned char)line[2] == 0xBF)
    {
        memmove(line, line + 3, strlen(line + 3) + 1);
    }
    line[strcspn(line, "\r\n")] = '\0';
    if (strcmp(line, required_header) == 0)
        expected_cols = 5;
    else if (strcmp(line, "xyz,distance_x,distance_y,state,junction,RSSI") == 0)
        expected_cols = 6;
    else if (strcmp(line, "xyz,distance_x,distance_y,state,junction,RSSI,pallet_id") == 0)
        expected_cols = 7;
    else if (strcmp(line, "xyz,distance_x,distance_y,state,junction,RSSI,pallet_id,location") == 0)
        expected_cols = 8;
    else
    {
        snprintf(error, error_size, "点位地图表头不匹配");
        fclose(input);
        return 0;
    }

    while (fgets(line, sizeof(line), input))
    {
        char* fields[MAP_MAX_FIELD_COUNT + 2] = {0};
        LocalTaskPoint point;
        int state;
        int junction;
        int location;
        int count;

        ++line_no;
        line[strcspn(line, "\r\n")] = '\0';
        if (!line[0])
            continue;
        count = CsvSplitLine(line, fields, MAP_MAX_FIELD_COUNT + 2);
        if (count != expected_cols ||
            !ParseMapPoint(fields[0], &point) ||
            !CsvParseInt(fields[3], &state) ||
            !CsvParseInt(fields[4], &junction) ||
            (state != 0 && state != 1 && state != 2) ||
            (junction != 0 && junction != 1))
        {
            snprintf(error, error_size, "点位地图第%d行格式非法", line_no);
            fclose(input);
            return 0;
        }
        location = (junction == 0) ? 1 : 0;
        if (expected_cols >= 8)
        {
            if (!CsvParseInt(fields[7], &location) || (location != 0 && location != 1))
            {
                snprintf(error, error_size, "点位地图第%d行location非法", line_no);
                fclose(input);
                return 0;
            }
        }
        if (PointsEqual(&point, &task->pickup))
        {
            if (pickup_found)
            {
                snprintf(error, error_size, "取货点在地图中重复");
                fclose(input);
                return 0;
            }
            *pickup_state = state;
            *pickup_junction = junction;
            pickup_found = 1;
        }
        if (PointsEqual(&point, &task->dropoff))
        {
            if (dropoff_found)
            {
                snprintf(error, error_size, "放货点在地图中重复");
                fclose(input);
                return 0;
            }
            *dropoff_state = state;
            *dropoff_junction = junction;
            if (dropoff_location)
                *dropoff_location = location;
            dropoff_found = 1;
        }
    }
    fclose(input);
    if (!pickup_found || !dropoff_found)
    {
        snprintf(error, error_size, "%s不在点位地图中",
                 !pickup_found ? "取货点" : "放货点");
        return 0;
    }
    return 1;
}

// 等待真实扫码和车辆安全条件就绪，就绪后写入车辆状态并返回1。
// 首次就绪及转弯板交接以扫码定位；刚完成的非转弯板任务以电机确认位置交接。
// 其他情况下扫码有效时在RamData_mutex内把扫码坐标同步到TP_target_point，
// 并在同一把锁内复制同一时刻的车辆状态。
// 收到停止请求时返回0，此时输出的车辆状态不可用。
static int WaitForVehicleReady(LocalTaskVehicleSnapshot* snapshot,
                               const LocalTaskPoint* expected_position)
{
    scan_data_t scan_snapshot;
    int log_elapsed_ms = 0;

    if (!snapshot)
        return 0;

    memset(&scan_snapshot, 0, sizeof(scan_snapshot));

    // 未收到程序退出请求时，每200毫秒检查一次
    while (!g_local_task_stop_requested)
    {
        int scan_ready;
        int position_matches;
        int confirmed_nonjunction = 0;

        // 读取扫码状态、通信状态和点位坐标
        Get_Scan_Data(&scan_snapshot);
        // 扫码就绪要求本次扫码成功、通信未超时，且三个坐标都在协议范围内。
        scan_ready = scan_snapshot.scan_flag == 1 &&
                     scan_snapshot.commu_timeout == 0 &&
                     CoordinateValid(scan_snapshot.x) &&
                     CoordinateValid(scan_snapshot.y) &&
                     CoordinateValid(scan_snapshot.z);
        position_matches = !expected_position ||
            (scan_snapshot.x == expected_position->x &&
             scan_snapshot.y == expected_position->y &&
             scan_snapshot.z == expected_position->z);

        // Step 1：同一进程刚完成的非转弯板任务没有终点码，保留电机确认的内部位置。
        LocalExecution_BeginObservation();
        pthread_mutex_lock(&RamData_mutex);
        if (g_confirmed_nonjunction_handoff.valid)
        {
            confirmed_nonjunction =
                LocalExecution_Generation() ==
                    g_confirmed_nonjunction_handoff.action_generation &&
                RamData.TP_target_point[0] == g_confirmed_nonjunction_handoff.point.x &&
                RamData.TP_target_point[1] == g_confirmed_nonjunction_handoff.point.y &&
                RamData.TP_target_point[2] == g_confirmed_nonjunction_handoff.point.z &&
                RamData.taskResult == 0 && RamData.hasrack == 0 &&
                (!expected_position ||
                 (expected_position->x == g_confirmed_nonjunction_handoff.point.x &&
                  expected_position->y == g_confirmed_nonjunction_handoff.point.y &&
                  expected_position->z == g_confirmed_nonjunction_handoff.point.z));
            if (!confirmed_nonjunction)
                g_confirmed_nonjunction_handoff.valid = 0;
        }
        // Step 2：没有可信的非转弯板交接记录时，沿用扫码定位和交接点匹配。
        if (!confirmed_nonjunction && scan_ready && position_matches)
        {
            RamData.TP_target_point[0] = scan_snapshot.x;
            RamData.TP_target_point[1] = scan_snapshot.y;
            RamData.TP_target_point[2] = scan_snapshot.z;
        }
        snapshot->position.x = RamData.TP_target_point[0];
        snapshot->position.y = RamData.TP_target_point[1];
        snapshot->position.z = RamData.TP_target_point[2];
        snapshot->hasrack = RamData.hasrack ? 1 : 0;
        snapshot->run_begin = RamData.run_begin;
        snapshot->run_mode = RamData.run_mode;
        snapshot->web_mode = RamData.web_mode;
        snapshot->err_total = RamData.err_total;
        snapshot->run_all_map = RamData.run_all_map;
        snapshot->task_result = RamData.taskResult;
        snapshot->jack_dir = RamData.jack_dir;
        memcpy(snapshot->err_state, RamData.Err_state, sizeof(snapshot->err_state));
        pthread_mutex_unlock(&RamData_mutex);
        LocalExecution_EndObservation();

        // 非转弯板不要求新扫码，但仍要求通信正常、任务成功、停车和无故障。
        if ((confirmed_nonjunction ? scan_snapshot.commu_timeout == 0 :
             scan_ready && position_matches) &&
            (!confirmed_nonjunction || snapshot->task_result == 0) &&
            snapshot->run_begin == 0 &&
            snapshot->run_mode == 1 && snapshot->web_mode == 1 &&
            snapshot->err_total == 0 &&
            snapshot->run_all_map == 0)
        {
            LOG_INFO("[local_task] 车辆状态已就绪: point=%d/%d/%d, mode=%d, source=%s",
                     snapshot->position.x, snapshot->position.y,
                     snapshot->position.z, snapshot->run_mode,
                     confirmed_nonjunction ? "nonjunction_motor" : "scan");
            return 1;
        }

        // 首次及每5秒打印一次等待状态，避免循环日志刷屏。
        if (log_elapsed_ms == 0)
        {
            LOG_INFO("[local_task] 等待车辆状态就绪: scan=%d, timeout=%d, scan_point=%d/%d/%d, run=%d, mode=%d, web_mode=%d, err=%d, traversal=%d",
                     scan_snapshot.scan_flag, scan_snapshot.commu_timeout,
                     scan_snapshot.x, scan_snapshot.y, scan_snapshot.z,
                     snapshot->run_begin, snapshot->run_mode, snapshot->web_mode,
                     snapshot->err_total, snapshot->run_all_map);
            if (!confirmed_nonjunction && scan_ready && !position_matches)
                LOG_ERROR("[local_task] 连续任务交接位置不一致: expected=%d/%d/%d, scan=%d/%d/%d; 禁止下发下一段移动",
                          expected_position->x, expected_position->y,
                          expected_position->z, scan_snapshot.x,
                          scan_snapshot.y, scan_snapshot.z);
        }
        usleep(LOCAL_TASK_READY_WAIT_MS * 1000);
        log_elapsed_ms += LOCAL_TASK_READY_WAIT_MS;
        if (log_elapsed_ms >= 5000)
            log_elapsed_ms = 0;
    }

    LOG_INFO("[local_task] 收到停止请求, 结束车辆状态等待");
    return 0;
}

// 入库线程的前置就绪关口；不读取或修改任何业务CSV。
int LocalTaskPlanner_WaitUntilReady(void)
{
    LocalTaskVehicleSnapshot snapshot;
    memset(&snapshot, 0, sizeof(snapshot));
    return WaitForVehicleReady(&snapshot, NULL);
}

// 将规划路径拼接成“点位 -> 点位”格式输出；仅用于日志，不改变规划结果。
static void LogPathLine(const char* title,
                        const RecoveryPathPoint* points, size_t count)
{
    char* text;
    size_t buffer_size;
    size_t used = 0;
    size_t index;

    (void)title; // LOG_DISABLE构建中日志宏不会引用该参数。

    if (!points || count == 0)
    {
        LOG_INFO("[local_task] %s: 无", title);
        return;
    }
    if (count > (((size_t)-1) - 1) / 48)
    {
        LOG_ERROR("[local_task] %s过长,无法输出", title);
        return;
    }
    buffer_size = count * 48 + 1;
    text = (char*)malloc(buffer_size);
    if (!text)
    {
        LOG_ERROR("[local_task] %s日志内存分配失败", title);
        return;
    }
    text[0] = '\0';
    for (index = 0; index < count; ++index)
    {
        int written = snprintf(text + used, buffer_size - used,
                               "%s%d/%d/%d", index ? " -> " : "",
                               points[index].x, points[index].y, points[index].z);
        if (written < 0 || (size_t)written >= buffer_size - used)
        {
            free(text);
            LOG_ERROR("[local_task] %s日志生成失败", title);
            return;
        }
        used += (size_t)written;
    }
    LOG_INFO("[local_task] %s: %s", title, text);
    free(text);
}

// 规划并打印一个MOVE步骤。
// 成功后plan内存归调用方持有，需要用RecoveryPlanner_FreeResult释放。
// 起终点相同时不分配路径并直接视为成功，plan保持清零状态。
static int PlanAndLogMove(int step, const char* map_file,
                          const LocalTaskPoint* start,
                          const LocalTaskPoint* target, int hasrack,
                          RecoveryPlanResult* plan)
{
    char error[256] = {0};
    int result;

    (void)step; // LOG_DISABLE构建中日志宏不会引用该参数。

    if (!plan)
        return 0;
    memset(plan, 0, sizeof(*plan));
    if (PointsEqual(start, target))
    {
        LOG_INFO("[local_task] STEP %d MOVE省略: 已在 %d/%d/%d, hasrack=%d",
                 step, target->x, target->y, target->z, hasrack);
        return 1;
    }

    result = RecoveryPlanner_PlanToTarget(
        map_file, start->x, start->y, start->z, hasrack,
        target->x, target->y, target->z,
        plan, error, sizeof(error));
    if (result != RECOVERY_PLAN_OK)
    {
        LOG_ERROR("[local_task] STEP %d MOVE规划失败: code=%d, reason=%s",
                  step, result, error[0] ? error : "未知");
        RecoveryPlanner_FreeResult(plan);
        return 0;
    }

    LOG_INFO("[local_task] STEP %d MOVE: %d/%d/%d -> %d/%d/%d, hasrack=%d, distance=%lldmm",
             step, start->x, start->y, start->z,
             target->x, target->y, target->z,
             hasrack, plan->total_distance);
    // 完整路径是逐点结果，执行路径是压缩后的直线段端点，下发时只用后者。
    LogPathLine("完整路径", plan->points, plan->count);
    LogPathLine("执行路径", plan->waypoints, plan->waypoint_count);
    return 1;
}

// 释放单任务持有的两段规划结果，并清零任务上下文，允许重复安全调用。
static void FreeLocalTaskPlan(LocalTaskPlan* plan)
{
    if (!plan)
        return;
    RecoveryPlanner_FreeResult(&plan->to_pickup);
    RecoveryPlanner_FreeResult(&plan->to_dropoff);
    memset(plan, 0, sizeof(*plan));
}

// 使用车辆就绪时记录的状态生成单次取放货计划，成功返回0，失败返回-1。
// 本函数只读取任务/地图并保存路径，不下发动作，也不修改CSV货位状态。
// 前置条件：当前位置、A、B必须同层；车辆状态中的hasrack必须等于initial_hasrack。
// 因此队列中除第一条外的任务只能是initial_hasrack=0，
// 上一条任务放货结束后车辆必然为空车。
static LocalTaskPlanResult PlanTaskWithSnapshot(
    const char* map_file, const LocalTaskInput* input,
    const LocalTaskVehicleSnapshot* snapshot, LocalTaskPlan* plan)
{
    LocalTaskInput* task;
    char error[256] = {0};
    int pickup_state = -1;
    int dropoff_state = -1;
    int step = 1;

    int dropoff_location = 0;

    if (!input || !snapshot || !plan)
    {
        LOG_ERROR("[local_task] 任务输入、车辆当前状态或规划结果为空");
        return LOCAL_TASK_PLAN_FAILED;
    }
    memset(plan, 0, sizeof(*plan));
    task = &plan->input;
    *task = *input;
    if (!ReadTaskPointStates(map_file, task, &pickup_state, &dropoff_state,
                             &plan->pickup_junction, &plan->dropoff_junction,
                             &dropoff_location, error, sizeof(error)))
    {
        LOG_ERROR("[local_task] 校验任务点失败: %s", error);
        return LOCAL_TASK_PLAN_FAILED;
    }
    if (!task->is_move_only &&
        !LocalStorage_CanDrop(task->task_id, task->dropoff.x,
                              task->dropoff.y, task->dropoff.z,
                              dropoff_location))
    {
        LOG_ERROR("[local_task] 放货点 %d/%d/%d 不允许存货(location=%d)",
                  task->dropoff.x, task->dropoff.y, task->dropoff.z, dropoff_location);
        return LOCAL_TASK_PLAN_FAILED;
    }

    LOG_INFO("[local_task] task_id=%s", task->task_id);
    LOG_INFO("[local_task] vehicle_position=%d/%d/%d, RamData.hasrack=%d, initial_hasrack=%d",
             snapshot->position.x, snapshot->position.y, snapshot->position.z,
             snapshot->hasrack, task->initial_hasrack);

    if (!CoordinateValid(snapshot->position.x) ||
        !CoordinateValid(snapshot->position.y) ||
        !CoordinateValid(snapshot->position.z) ||
        snapshot->run_begin != order_stop || snapshot->run_mode != 1 ||
        snapshot->err_total != 0 || snapshot->run_all_map != 0)
    {
        LOG_ERROR("[local_task] 车辆状态不允许规划: point=%d/%d/%d, run=%d, mode=%d, err=%d, traversal=%d",
                  snapshot->position.x, snapshot->position.y, snapshot->position.z,
                  snapshot->run_begin, snapshot->run_mode,
                  snapshot->err_total, snapshot->run_all_map);
        return LOCAL_TASK_PLAN_FAILED;
    }
    if (snapshot->hasrack != task->initial_hasrack)
    {
        LOG_ERROR("[local_task] 任务载货状态与车辆实时状态不一致");
        return LOCAL_TASK_PLAN_FAILED;
    }
    if (snapshot->position.z != task->pickup.z ||
        snapshot->position.z != task->dropoff.z)
    {
        LOG_ERROR("[local_task] 第一阶段只支持当前位置、取货点和放货点处于同一层");
        return LOCAL_TASK_PLAN_FAILED;
    }

    if (task->is_move_only)
    {
        // 空车 AB 点移动任务：全程无载货（hasrack=0），先到起点 A（已在 A 则省略），再到终点 B。
        if (!PlanAndLogMove(step++, map_file, &snapshot->position,
                            &task->pickup, 0, &plan->to_pickup))
            return LOCAL_TASK_PLAN_FAILED;
        if (!PlanAndLogMove(step++, map_file, &task->pickup,
                            &task->dropoff, 0, &plan->to_dropoff))
            return LOCAL_TASK_PLAN_FAILED;
        return LOCAL_TASK_PLAN_SUCCESS;
    }

    if (task->initial_hasrack == 0)
    {
        // 空车任务：A必须有货可取，B必须为空货位。
        if (pickup_state != 2)
        {
            LOG_WARN("[local_task] 取货条件阻塞: A点必须有货(state=2), actual=%d",
                     pickup_state);
            return LOCAL_TASK_PLAN_BLOCKED;
        }
        if (!PointsEqual(&task->pickup, &task->dropoff) && dropoff_state != 0)
        {
            LOG_WARN("[local_task] 放货条件阻塞: B点必须为空(state=0), actual=%d",
                     dropoff_state);
            return LOCAL_TASK_PLAN_BLOCKED;
        }
        if (!PlanAndLogMove(step++, map_file, &snapshot->position,
                            &task->pickup, 0, &plan->to_pickup))
            return LOCAL_TASK_PLAN_FAILED;
        LOG_INFO("[local_task] STEP %d PICKUP: point=%d/%d/%d, expected_hasrack_after=1",
                 step++, task->pickup.x, task->pickup.y, task->pickup.z);
        
        if (PointsEqual(&task->pickup, &task->dropoff))
            LOG_WARN("[local_task] 取货点与放货点相同, 将执行原地取放货序列");
        
        // A->B在A点仍为state=2时规划，规划器对起点本身不做载货阻塞，因此可行。
        if (!PlanAndLogMove(step++, map_file, &task->pickup,
                            &task->dropoff, 1, &plan->to_dropoff))
            return LOCAL_TASK_PLAN_FAILED;
    }
    else
    {
        // 已载货任务：不使用A点，只要求B为空货位。
        if (dropoff_state != 0)
        {
            LOG_ERROR("[local_task] 已载货任务的放货点必须为state=0, actual=%d",
                      dropoff_state);
            return LOCAL_TASK_PLAN_FAILED;
        }
        LOG_INFO("[local_task] initial_hasrack=1, 跳过取货点和PICKUP动作");
        if (!PlanAndLogMove(step++, map_file, &snapshot->position,
                            &task->dropoff, 1, &plan->to_dropoff))
            return LOCAL_TASK_PLAN_FAILED;
    }

    LOG_INFO("[local_task] STEP %d DROPOFF: point=%d/%d/%d, expected_hasrack_after=0",
             step, task->dropoff.x, task->dropoff.y, task->dropoff.z);
    return LOCAL_TASK_PLAN_SUCCESS;
}

// 在RamData_mutex内读取执行状态；位置取自TP_target_point，不直接读取扫码器。
// TP_target_point由电机层在到点后写入，因此可作为“已到达”的判据。
static void CaptureExecutionSnapshot(LocalTaskVehicleSnapshot* snapshot)
{
    IO_rec_data_t io_snapshot;

    memset(&io_snapshot, 0, sizeof(io_snapshot));
    LocalExecution_BeginObservation();
    pthread_mutex_lock(&RamData_mutex);
    snapshot->position.x = RamData.TP_target_point[0];
    snapshot->position.y = RamData.TP_target_point[1];
    snapshot->position.z = RamData.TP_target_point[2];
    snapshot->hasrack = RamData.hasrack ? 1 : 0;
    snapshot->run_begin = RamData.run_begin;
    snapshot->run_mode = RamData.run_mode;
    snapshot->web_mode = RamData.web_mode;
    snapshot->err_total = RamData.err_total;
    snapshot->run_all_map = RamData.run_all_map;
    snapshot->task_result = RamData.taskResult;
    memcpy(snapshot->err_state, RamData.Err_state, sizeof(snapshot->err_state));
    snapshot->pallet_sensor_state = RamData.palletSensorState;
    snapshot->jack_dir = RamData.jack_dir;
    snapshot->action_generation = LocalExecution_Generation();
    pthread_mutex_unlock(&RamData_mutex);
    LocalExecution_EndObservation();

    // IO使用独立互斥锁读取；与RamData字段读取时间接近，但无法保证两组数据来自同一时刻。
    if (Get_IO_Data(&io_snapshot) == 0)
    {
        snapshot->front_thing = io_snapshot.Front_thing;
        snapshot->back_thing = io_snapshot.Back_thing;
    }
    else
    {
        snapshot->front_thing = -1;
        snapshot->back_thing = -1;
    }
}

// 判断当前阶段能继续执行、需要暂停，还是必须失败退出。
static LocalTaskExecResult EvaluateExecutionState(
    const LocalTaskVehicleSnapshot* snapshot)
{
    LocalTaskRuntimeState state;

    if (g_local_task_stop_requested)
        return LOCAL_TASK_EXEC_STOPPED;
    if (!snapshot)
        return LOCAL_TASK_EXEC_FAILED;

    // 车辆模式或故障在动作期间变化时，停止推进当前阶段。
    state = LocalTaskResume_ClassifyRuntime(
        snapshot->err_total, snapshot->run_mode, snapshot->web_mode,
        snapshot->run_all_map, snapshot->err_state);
    if (state == LOCAL_TASK_RUNTIME_READY)
        return LOCAL_TASK_EXEC_SUCCESS;

    LOG_ERROR("[local_task] 当前阶段执行条件变化: result=%s, mode=%d, web_mode=%d, vehicle_ready=%d, traversal=%d, run=%d, taskResult=%d, hasrack=%d, point=%d/%d/%d",
              state == LOCAL_TASK_RUNTIME_PAUSED ? "PAUSED" : "FAILED",
              snapshot->run_mode, snapshot->web_mode,
              snapshot->err_total == 0, snapshot->run_all_map, snapshot->run_begin,
              snapshot->task_result, snapshot->hasrack,
              snapshot->position.x, snapshot->position.y, snapshot->position.z);
    return state == LOCAL_TASK_RUNTIME_PAUSED ?
           LOCAL_TASK_EXEC_PAUSED : LOCAL_TASK_EXEC_FAILED;
}

static const char* TaskConditionText(LocalTaskCondition condition)
{
    switch (condition)
    {
        case LOCAL_TASK_CONDITION_PREFLIGHT:
            return "任务A/B货位条件";
        case LOCAL_TASK_CONDITION_PICKUP:
            return "A点取货条件";
        case LOCAL_TASK_CONDITION_DROPOFF:
            return "B点放货条件";
        default:
            return "未知任务条件";
    }
}

// 从position_data.csv重新加载后核验A/B货位。
// 返回1表示条件满足，0仅表示货位条件不满足；-1是不可恢复数据错误，
// -2是可有限重试的I/O/预占。这里同时核对货位state和托盘绑定；
// 点位、距离或junction变化由地图热加载拒绝。
static int TaskConditionReady(const LocalTaskInput* task,
                              LocalTaskCondition condition,
                              int* pickup_state, int* dropoff_state)
{
    int pickup = -1;
    int dropoff = -1;
    char pickup_pallet[LOCAL_TASK_ID_MAX];
    char dropoff_pallet[LOCAL_TASK_ID_MAX];
    PositionDataResult loaded = PositionDataReloadStatesDetailed();

    // Step 1：先读取最新地图；临时预占或I/O问题交给调用方重试。
    if (loaded != POSITION_DATA_OK) {
        LOG_WARN("[local_task] 货位数据核验: reason=%s", PositionDataResultText(loaded));
        if (loaded == POSITION_DATA_BUSY_RESERVED || loaded == POSITION_DATA_IO_RETRYABLE) return -2;
        return -1;
    }
    if (!task ||
        !PositionDataGetPointBinding((unsigned int)task->pickup.x,
                                     (unsigned int)task->pickup.y,
                                     (unsigned int)task->pickup.z,
                                     &pickup, NULL, pickup_pallet,
                                     sizeof(pickup_pallet)) ||
        !PositionDataGetPointBinding((unsigned int)task->dropoff.x,
                                     (unsigned int)task->dropoff.y,
                                     (unsigned int)task->dropoff.z,
                                     &dropoff, NULL, dropoff_pallet,
                                     sizeof(dropoff_pallet)))
        return -1;

    if (pickup_state)
        *pickup_state = pickup;
    if (dropoff_state)
        *dropoff_state = dropoff;
    // Step 2：取货要求源点绑定本托盘，放货要求目标点空闲且无绑定。
    if (condition == LOCAL_TASK_CONDITION_PICKUP)
        return pickup == 2 && strcmp(pickup_pallet, task->pallet_id) == 0;
    if (condition == LOCAL_TASK_CONDITION_DROPOFF)
        return dropoff == 0 && !dropoff_pallet[0];
    return pickup == 2 && strcmp(pickup_pallet, task->pallet_id) == 0 &&
           (PointsEqual(&task->pickup, &task->dropoff) ||
            (dropoff == 0 && !dropoff_pallet[0]));
}

// 网页任务异常恢复已移除：A点无货、B点有货或规划失败不再挂起等待网页按钮，
// 而是立即记录本次失败原因并返回失败/停止，由调用方将任务标为失败并退出。
static LocalTaskExecResult WaitForTaskCondition(
    LocalTaskExecutionContext* context, const LocalTaskInput* task,
    LocalTaskCondition condition, int expected_hasrack,
    const LocalTaskPoint* required_position,
    LocalTaskVehicleSnapshot* resumed_snapshot)
{
    LocalTaskExceptionReason reason;
    const char* condition_text = TaskConditionText(condition);

    (void)task;
    (void)expected_hasrack;
    (void)required_position;
    (void)resumed_snapshot;
    (void)condition_text;

    if (!context)
        return LOCAL_TASK_EXEC_FAILED;
    reason = context->pending_reason != LOCAL_TASK_EXCEPTION_NONE ?
        context->pending_reason :
        (condition == LOCAL_TASK_CONDITION_DROPOFF ?
             LOCAL_TASK_EXCEPTION_DROPOFF_OCCUPIED :
             LOCAL_TASK_EXCEPTION_PICKUP_EMPTY);
    PublishTerminalTaskException(context, reason,
                                 LOCAL_TASK_VALIDATION_STATE_CONFLICT);
    LOG_ERROR("[local_task] TASK FAILED: task_index=%lu, phase=%d, reason=%s; 已停止当前任务",
              (unsigned long)context->task_index, (int)context->phase,
              condition_text);
    return g_local_task_stop_requested ?
        LOCAL_TASK_EXEC_STOPPED : LOCAL_TASK_EXEC_FAILED;
}

// 网页任务异常恢复已移除：动作执行期间发生故障、暂停或转弯板扫码冲突时，
// 立即记录本次失败原因并返回失败/停止，不挂起等待人工网页恢复。
static LocalTaskExecResult WaitForRecoverableResume(
    LocalTaskExecutionContext* context, LocalTaskVehicleSnapshot* snapshot)
{
    LocalTaskExceptionReason reason;

    (void)snapshot;
    if (!context)
        return LOCAL_TASK_EXEC_FAILED;
    reason = context->pending_reason;
    if (reason == LOCAL_TASK_EXCEPTION_NONE)
    {
        if (context->phase == LOCAL_TASK_PHASE_MOVE_TO_PICKUP ||
            context->phase == LOCAL_TASK_PHASE_MOVE_TO_DROPOFF)
            reason = LOCAL_TASK_EXCEPTION_NOT_ARRIVED;
        else if (context->phase == LOCAL_TASK_PHASE_PICKUP)
            reason = LOCAL_TASK_EXCEPTION_PICKUP_FAILED;
        else
            reason = LOCAL_TASK_EXCEPTION_DROPOFF_FAILED;
    }
    PublishTerminalTaskException(context, reason,
                                 LOCAL_TASK_VALIDATION_VEHICLE_NOT_READY);
    LOG_ERROR("[local_task] TASK FAILED: task_index=%lu, phase=%d, reason=%d; 已停止当前任务",
              (unsigned long)context->task_index, (int)context->phase,
              (int)reason);
    return g_local_task_stop_requested ?
        LOCAL_TASK_EXEC_STOPPED : LOCAL_TASK_EXEC_FAILED;
}

// 在电机报告到点后等待本段下发之后的新扫码；不一致则暂停，不能推进阶段。
static LocalTaskExecResult VerifyMoveArrivalScan(const LocalMovePoint* end,
                                                 unsigned int dispatch_scan_sequence)
{
    long long started = GetMonotonicTimeMs();
    scan_data_t scan = {0};
    if (!end || started < 0)
        return LOCAL_TASK_EXEC_FAILED;
    while (!g_local_task_stop_requested)
    {
        LocalTaskVehicleSnapshot vehicle;
        long long now = GetMonotonicTimeMs();
        Get_Scan_Data(&scan);
        CaptureExecutionSnapshot(&vehicle);
        if (EvaluateExecutionState(&vehicle) != LOCAL_TASK_EXEC_SUCCESS)
            return LOCAL_TASK_EXEC_PAUSED;
        if (scan.scan_flag == 1 && scan.commu_timeout == 0 &&
            scan.valid_sequence != dispatch_scan_sequence &&
            scan.x == end->x && scan.y == end->y && scan.z == end->z)
            return LOCAL_TASK_EXEC_SUCCESS;
        if (now < 0 || now - started >= LOCAL_TASK_ARRIVAL_SCAN_WAIT_MS)
        {
            LOG_ERROR("[local_task] 到点扫码不一致: expected=%d/%d/%d, scan=%d/%d/%d, scan_seq=%u, dispatch_seq=%u; 停止后续动作",
                      end->x, end->y, end->z, scan.x, scan.y, scan.z,
                      (unsigned int)scan.valid_sequence,
                      dispatch_scan_sequence);
            return LOCAL_TASK_EXEC_SCAN_MISMATCH;
        }
        usleep(LOCAL_TASK_EXEC_TICK_MS * 1000);
    }
    return LOCAL_TASK_EXEC_STOPPED;
}

// 下发前核验一个载货直线段，全部安全返回1，数据异常或存在障碍返回0。
// 路径压缩会省略直线中间点，只看waypoints两端可能漏掉途经货物。
// 当前地图邻接坐标每次增减1，因此逐格扫描能覆盖被压缩掉的所有点。
// 跳过车辆当前所在的起点（允许作为取货起点有货），包含移动终点；
// 不修改占用、不搬走障碍，也不在此自动重规划。单车串行时依赖地图与实物一致。
static int LoadedSegmentIsClear(const LocalMovePoint* start, const LocalMovePoint* end)
{
    int x, y, dx, dy;
    if (!start || !end || start->z != end->z ||
        start->x <= 0 || start->x > UCHAR_MAX || start->y <= 0 || start->y > UCHAR_MAX ||
        end->x <= 0 || end->x > UCHAR_MAX || end->y <= 0 || end->y > UCHAR_MAX ||
        start->z <= 0 || start->z > UCHAR_MAX ||
        ((start->x == end->x) == (start->y == end->y)))
        return 0;
    // 每次载货段下发前都重新从文件读最新货位状态，避免沿用旧数据；同时校验地图结构未被改坏。
    PositionDataResult loaded = PositionDataReloadStatesDetailed();
    if (loaded != POSITION_DATA_OK)
    {
        LOG_ERROR("[local_task] 载货路径核验无法加载地图: %s", PositionDataResultText(loaded));
        return 0;
    }
    // 方向步长取-1、0、1；前面的检查保证同层、单轴且不是零长度段。
    dx = (end->x > start->x) - (end->x < start->x);
    dy = (end->y > start->y) - (end->y < start->y);
    x = start->x;
    y = start->y;
    do {
        int state, junction;
        char pallet[64];
        x += dx;
        y += dy;
        // 空闲state还必须没有托盘绑定；缺点或绑定矛盾时按不可通行处理。
        if (!PositionDataGetPointBinding((unsigned int)x, (unsigned int)y,
                                         (unsigned int)start->z, &state, &junction,
                                         pallet, sizeof(pallet)) ||
            state != 0 || pallet[0])
        {
            LOG_ERROR("[local_task] 载货路径点不可通行: %d/%d/%d", x, y, start->z);
            return 0;
        }
    } while (x != end->x || y != end->y);
    return 1;
}

// 将单程规划出的压缩关键点（起点、转弯点、终点）同步到状态上报层，供 Web 绘制完整折线。
static void PublishPlannedMovePath(const RecoveryPlanResult* plan)
{
    ShuttleLocalPathPoint points[SHUTTLE_LOCAL_STATE_MAX_WAYPOINTS];
    size_t out_count = 0;
    size_t i;

    if (!plan || !plan->waypoints || plan->waypoint_count < 2)
    {
        Fleet_Reporter_ClearPlannedPath();
        return;
    }

    for (i = 0; i < plan->waypoint_count; ++i)
    {
        const RecoveryPathPoint* wp = &plan->waypoints[i];
        ShuttleLocalPathPoint pt;
        if (wp->x <= 0 || wp->x > UCHAR_MAX ||
            wp->y <= 0 || wp->y > UCHAR_MAX ||
            wp->z <= 0 || wp->z > UCHAR_MAX)
            continue;
        pt.x = (uint8_t)wp->x;
        pt.y = (uint8_t)wp->y;
        pt.z = (uint8_t)wp->z;
        if (out_count < SHUTTLE_LOCAL_STATE_MAX_WAYPOINTS)
            points[out_count++] = pt;
        else
            points[SHUTTLE_LOCAL_STATE_MAX_WAYPOINTS - 1] = pt;
    }

    Fleet_Reporter_SetPlannedPath(points, out_count, SHUTTLE_TASK_SOURCE_SELF);
}

// 按压缩路径逐段下发MOVE。下发前核验车辆安全条件、载货状态、起点，
// 载货时另核验整段沿途占用；下发后等待停车、成功和电机位置到达终点。
// 仅转弯板终点校验新扫码。无移动段时直接返回SUCCESS。
static LocalTaskExecResult ExecuteMovePlanBody(
    int step, const RecoveryPlanResult* plan, int hasrack,
    LocalTaskPoint* scan_expected)
{
    size_t index;

    (void)step; // LOG_DISABLE构建中日志宏不会引用该参数。

    if (!plan || plan->waypoint_count < 2)
        return LOCAL_TASK_EXEC_SUCCESS;

    for (index = 1; index < plan->waypoint_count; ++index)
    {
        const RecoveryPathPoint* previous = &plan->waypoints[index - 1];
        const RecoveryPathPoint* next = &plan->waypoints[index];
        LocalMovePoint start = {previous->x, previous->y, previous->z};
        LocalMovePoint end = {next->x, next->y, next->z};
        long long phase_start = GetMonotonicTimeMs();
        long long action_start = -1;
        // dispatched区分“尚未下发”和“已下发正在等待到点”两个阶段。
        int dispatched = 0;
        uint64_t dispatched_generation = 0;
        unsigned int dispatch_scan_sequence = 0;

        if (phase_start < 0)
            return LOCAL_TASK_EXEC_FAILED;
        while (!g_local_task_stop_requested)
        {
            LocalTaskVehicleSnapshot snapshot;
            LocalTaskExecResult state_result;
            long long now = GetMonotonicTimeMs();

            if (now < 0)
                return LOCAL_TASK_EXEC_FAILED;
            CaptureExecutionSnapshot(&snapshot);
            state_result = EvaluateExecutionState(&snapshot);
            if (state_result != LOCAL_TASK_EXEC_SUCCESS)
                return state_result;

            if (dispatched && snapshot.action_generation != dispatched_generation)
                return LOCAL_TASK_EXEC_FAILED;
            if (snapshot.hasrack != (hasrack ? 1 : 0)) {
                if (dispatched) LocalExecution_RequestAbort(dispatched_generation);
                LOG_ERROR("[local_task] MOVE载货状态矛盾，已请求主控制线程停车");
                return LOCAL_TASK_EXEC_FAILED;
            }
            if (!dispatched)
            {
                int dispatch_result;

                if (snapshot.run_begin != order_stop)
                {
                    // 上一段动作尚未结束，继续等待车辆停下再下发本段。
                    if (now - phase_start > LOCAL_TASK_ACTION_TIMEOUT_MS)
                    {
                        LOG_ERROR("[local_task] STEP %d 等待第%lu段下发超时",
                                  step, (unsigned long)index);
                        return LOCAL_TASK_EXEC_FAILED;
                    }
                    usleep(LOCAL_TASK_EXEC_TICK_MS * 1000);
                    continue;
                }
                if (snapshot.position.x != start.x || snapshot.position.y != start.y ||
                    snapshot.position.z != start.z)
                {
                    LOG_ERROR("[local_task] STEP %d 当前点位与路径段起点不一致: current=%d/%d/%d, expected=%d/%d/%d",
                              step, snapshot.position.x, snapshot.position.y,
                              snapshot.position.z, start.x, start.y, start.z);
                    return LOCAL_TASK_EXEC_FAILED;
                }
                {
                    scan_data_t before_dispatch = {0};
                    Get_Scan_Data(&before_dispatch);
                    dispatch_scan_sequence = before_dispatch.valid_sequence;
                }
                // 取货后的入库和出库共用本入口；空车允许从托盘下方通行。
                // 校验失败直接结束本次执行，不把已发现有货的路径下发给电机。
                if (hasrack && !LoadedSegmentIsClear(&start, &end))
                    return LOCAL_TASK_EXEC_FAILED;
                dispatch_result = LocalMove_Dispatch(&start, &end, hasrack, next->junction);
                if (dispatch_result == LOCAL_MOVE_ERROR)
                    return LOCAL_TASK_EXEC_FAILED;
                if (dispatch_result == LOCAL_MOVE_BUSY)
                {
                    // 车辆暂时无法受理，保持dispatched为0并在超时前重试。
                    if (now - phase_start > LOCAL_TASK_ACTION_TIMEOUT_MS)
                        return LOCAL_TASK_EXEC_FAILED;
                    usleep(LOCAL_TASK_EXEC_TICK_MS * 1000);
                    continue;
                }
                dispatched = 1;
                dispatched_generation = LocalExecution_LastAcceptedGeneration();
                action_start = now;
                LOG_WARN("[local_task] EXEC STEP %d MOVE段 %lu/%lu 已下发: %d/%d/%d -> %d/%d/%d",
                         step, (unsigned long)index,
                         (unsigned long)(plan->waypoint_count - 1),
                         start.x, start.y, start.z, end.x, end.y, end.z);
            }
            else if (snapshot.run_begin == order_stop && snapshot.task_result == 0 &&
                     snapshot.position.x == end.x && snapshot.position.y == end.y &&
                     snapshot.position.z == end.z)
            {
                // 非转弯板没有定位板，途经转弯板的旧扫码不能用来否定电机到位结果。
                if (next->junction == 1)
                {
                    LocalTaskExecResult scan_result =
                        VerifyMoveArrivalScan(&end, dispatch_scan_sequence);
                    if (scan_result != LOCAL_TASK_EXEC_SUCCESS)
                    {
                        if (scan_result == LOCAL_TASK_EXEC_SCAN_MISMATCH && scan_expected)
                            *scan_expected = (LocalTaskPoint){end.x, end.y, end.z};
                        return scan_result;
                    }
                }
                // 两类终点均需电机到位；转弯板还需新扫码确认，才推进下一阶段。
                LOG_INFO("[local_task] EXEC STEP %d MOVE段 %lu/%lu 完成, 到达=%d/%d/%d",
                         step, (unsigned long)index,
                         (unsigned long)(plan->waypoint_count - 1),
                         end.x, end.y, end.z);
                break;
            }
            else if (now - action_start > LOCAL_TASK_ACTION_TIMEOUT_MS)
            {
                LOG_ERROR("[local_task] STEP %d MOVE段 %lu 执行超过120秒",
                          step, (unsigned long)index);
                return LOCAL_TASK_EXEC_FAILED;
            }

            usleep(LOCAL_TASK_EXEC_TICK_MS * 1000);
        }
        if (g_local_task_stop_requested)
            return LOCAL_TASK_EXEC_STOPPED;
    }
    return LOCAL_TASK_EXEC_SUCCESS;
}

// ExecuteMovePlan 外层包装：进入单程移动时上报完整折线，无论以何种结果退出都确保清理缓存。
static LocalTaskExecResult ExecuteMovePlan(
    int step, const RecoveryPlanResult* plan, int hasrack,
    LocalTaskPoint* scan_expected)
{
    LocalTaskExecResult result;

    if (!plan || plan->waypoint_count < 2)
        return LOCAL_TASK_EXEC_SUCCESS;

    PublishPlannedMovePath(plan);
    result = ExecuteMovePlanBody(step, plan, hasrack, scan_expected);
    Fleet_Reporter_ClearPlannedPath();
    return result;
}

// 下发并等待一次取货或放货动作，确认完成返回1。
// action只接受LOCAL_LOAD_PICKUP或LOCAL_LOAD_DROPOFF。
// 下发前要求：公共安全条件成立、载货状态等于required_hasrack、
// 已停车时当前位置等于point。
// 下发后等待“已停车 + taskResult为0 + 位置不变 + hasrack等于期望值”。
//
// RamData.hasrack只在顶升状态机确认动作成功后更新：取货为1、放货为0。
// 失败时电机层保持动作前hasrack，并设置错误码和停车状态。
//
// 返回SUCCESS、PAUSED、BLOCKED、FAILED或STOPPED；A无货/B有货进入BLOCKED。
static LocalTaskExecResult ExecuteLoadAction(
    int step, const LocalTaskInput* task, const LocalTaskPoint* point,
    int action, int junction)
{
    LocalMovePoint action_point = {point->x, point->y, point->z};
    // 取货前必须空车，放货前必须已载货。
    int required_hasrack = action == LOCAL_LOAD_PICKUP ? 0 : 1;
    // 动作完成后的期望载货状态。
    int expected_hasrack = action == LOCAL_LOAD_PICKUP ? 1 : 0;
    long long phase_start = GetMonotonicTimeMs();
    long long action_start = -1;
    // dispatched区分“尚未下发”和“已下发正在等待完成”两个阶段。
    int dispatched = 0;
    int data_attempts = 0;
    int reservation_attempts = 0;
    uint64_t dispatched_generation = 0;
    long long next_admission = 0;

    // 动作入口再次检查实际放货点，避免上层任务或恢复改点绕过数据库 location=1 约束。
    // 仅限制放货；OUT 仍允许在配置的交接点卸货。
    if (action == LOCAL_LOAD_DROPOFF)
    {
        int drop_location = 0;
        if (!LocalStorage_CanDropByPolicy(task->task_id, point->x, point->y, point->z))
            return LOCAL_TASK_EXEC_FAILED;
        if (!(LocalStorage_IsOutboundTask(task->task_id) &&
              LocalTaskConfig_IsHandoverPoint(point->x, point->y, point->z)))
        {
            if (!PositionDataGetPointLocation((unsigned int)point->x,
                                              (unsigned int)point->y,
                                              (unsigned int)point->z,
                                              &drop_location) ||
                !LocalStorage_CanDrop(task->task_id, point->x, point->y, point->z,
                                      drop_location))
                return LOCAL_TASK_EXEC_FAILED;
        }
    }

    (void)step; // LOG_DISABLE构建中日志宏不会引用该参数。

    if (phase_start < 0)
        return LOCAL_TASK_EXEC_FAILED;
    while (!g_local_task_stop_requested)
    {
        LocalTaskVehicleSnapshot snapshot;
        LocalTaskExecResult state_result;
        long long now = GetMonotonicTimeMs();

        if (now < 0)
            return LOCAL_TASK_EXEC_FAILED;
        CaptureExecutionSnapshot(&snapshot);
        state_result = EvaluateExecutionState(&snapshot);
        if (state_result != LOCAL_TASK_EXEC_SUCCESS)
            return state_result;

        if (dispatched && snapshot.action_generation != dispatched_generation)
            return LOCAL_TASK_EXEC_FAILED;
        if (!dispatched)
        {
            int dispatch_result;
            int expected_point_state = action == LOCAL_LOAD_PICKUP ? 2 : 0;
            int current_point_state = -1;
            int current_junction = junction;
            LocalTaskCondition condition = action == LOCAL_LOAD_PICKUP ?
                LOCAL_TASK_CONDITION_PICKUP : LOCAL_TASK_CONDITION_DROPOFF;

            if (now - phase_start > LOCAL_TASK_ACTION_TIMEOUT_MS)
                return LOCAL_TASK_EXEC_FAILED;
            if (snapshot.run_begin != order_stop || now < next_admission) {
                usleep(LOCAL_TASK_EXEC_TICK_MS * 1000);
                continue;
            }

            // 取货前必须为空车，放货前必须已经载货。
            if (snapshot.hasrack != required_hasrack)
            {
                LOG_ERROR("[local_task] STEP %d %s前载货状态不一致: expected=%d, actual=%d",
                          step, action == LOCAL_LOAD_PICKUP ? "取货" : "放货",
                          required_hasrack, snapshot.hasrack);
                return LOCAL_TASK_EXEC_FAILED;
            }
            if (snapshot.position.x != point->x || snapshot.position.y != point->y ||
                snapshot.position.z != point->z)
            {
                // 取放货是原地动作，已停车时位置必须正好是point。
                LOG_ERROR("[local_task] STEP %d 取放货点位不一致: current=%d/%d/%d, expected=%d/%d/%d",
                          step, snapshot.position.x, snapshot.position.y,
                          snapshot.position.z, point->x, point->y, point->z);
                return LOCAL_TASK_EXEC_FAILED;
            }
            // 动作下发前热加载并复核货位；B被占用时绝不下发放货。
            int condition_result = TaskConditionReady(task, condition, NULL, NULL);
            if (condition_result == -2) {
                if (++data_attempts >= 3) return LOCAL_TASK_EXEC_FAILED;
                next_admission = now + LOCAL_TASK_READY_WAIT_MS;
                continue;
            }
            if (condition_result < 0) return LOCAL_TASK_EXEC_FAILED;
            if (condition_result == 0) return LOCAL_TASK_EXEC_BLOCKED;
            if (!PositionDataGetPointState((unsigned int)point->x,
                                           (unsigned int)point->y,
                                           (unsigned int)point->z,
                                           &current_point_state, &current_junction) ||
                current_point_state != expected_point_state)
                return LOCAL_TASK_EXEC_BLOCKED;
            data_attempts = 0;

            // 在同一进程内原子复核并短时预占货位，封闭“复核通过到动作受理”
            // 之间的状态更新窗口。动作接口返回后立即释放，后续状态提交仍由
            // PositionDataUpdatePointBinding按期望旧状态和托盘号完成。
            if (!PositionDataReservePointState((unsigned int)point->x,
                                               (unsigned int)point->y,
                                               (unsigned int)point->z,
                                               expected_point_state))
            {
                if (++reservation_attempts >= 3) return LOCAL_TASK_EXEC_FAILED;
                next_admission = now + LOCAL_TASK_READY_WAIT_MS;
                continue;
            }
            reservation_attempts = 0;
            dispatch_result = LocalLoadAction_Dispatch(&action_point, action,
                                                       current_junction);
            PositionDataReleasePointStateReservation((unsigned int)point->x,
                                                     (unsigned int)point->y,
                                                     (unsigned int)point->z);
            if (dispatch_result == LOCAL_MOVE_ERROR)
                return LOCAL_TASK_EXEC_FAILED;
            if (dispatch_result == LOCAL_MOVE_BUSY)
            {
                next_admission = now + LOCAL_TASK_READY_WAIT_MS;
                // 车辆暂时无法受理，保持dispatched为0并在超时前重试。
                if (now - phase_start > LOCAL_TASK_ACTION_TIMEOUT_MS)
                {
                    LOG_ERROR("[local_task] STEP %d 等待%s下发超过120秒", step,
                              action == LOCAL_LOAD_PICKUP ? "取货" : "放货");
                    return LOCAL_TASK_EXEC_FAILED;
                }
                usleep(LOCAL_TASK_EXEC_TICK_MS * 1000);
                continue;
            }
            dispatched = 1;
            dispatched_generation = LocalExecution_LastAcceptedGeneration();
            action_start = now;
            LOG_WARN("[local_task] EXEC STEP %d %s已下发: point=%d/%d/%d",
                     step, action == LOCAL_LOAD_PICKUP ? "PICKUP" : "DROPOFF",
                     point->x, point->y, point->z);
        }
        else if (snapshot.run_begin == order_stop && snapshot.task_result == 0 &&
                 snapshot.hasrack == expected_hasrack &&
                 snapshot.position.x == point->x && snapshot.position.y == point->y &&
                 snapshot.position.z == point->z)
        {
            // 顶升电机动作结束，电机层已把taskResult置0并停车。
            LOG_INFO("[local_task] EXEC STEP %d %s完成: hasrack=%d",
                     step, action == LOCAL_LOAD_PICKUP ? "PICKUP" : "DROPOFF",
                     snapshot.hasrack);
            return LOCAL_TASK_EXEC_SUCCESS;
        }
        else if (now - action_start > LOCAL_TASK_ACTION_TIMEOUT_MS)
        {
            LOG_ERROR("[local_task] STEP %d %s执行超过120秒", step,
                      action == LOCAL_LOAD_PICKUP ? "取货" : "放货");
            return LOCAL_TASK_EXEC_FAILED;
        }
        usleep(LOCAL_TASK_EXEC_TICK_MS * 1000);
    }
    return LOCAL_TASK_EXEC_STOPPED;
}

// 执行单阶段 MOVE；遇故障、暂停或转弯板扫码不一致时记录失败原因并直接失败退出。
static LocalTaskExecResult ExecuteMovePhase(
    int step, const char* map_file, const LocalTaskPoint* target, int hasrack,
    const RecoveryPlanResult* initial_plan, LocalTaskExecutionContext* context)
{
    LocalTaskExecResult result;

    (void)map_file;
    context->target = *target;
    memset(&context->scan_expected, 0, sizeof(context->scan_expected));
    result = ExecuteMovePlan(step, initial_plan, hasrack,
                             &context->scan_expected);
    if (result == LOCAL_TASK_EXEC_SUCCESS)
    {
        SetRecoveryStatus(LOCAL_TASK_RECOVERY_IDLE);
        return result;
    }
    if (result == LOCAL_TASK_EXEC_STOPPED)
        return result;
    context->pending_reason = result == LOCAL_TASK_EXEC_SCAN_MISMATCH ?
        LOCAL_TASK_EXCEPTION_STATE_INCONSISTENT : LOCAL_TASK_EXCEPTION_NOT_ARRIVED;
    return WaitForRecoverableResume(context, NULL);
}

// 执行单阶段取放货；货位条件不满足或动作失败时记录失败原因并直接失败退出，
// 不再挂起等待网页人工恢复。
static LocalTaskExecResult ExecuteLoadPhase(
    int step, const LocalTaskInput* task, const LocalTaskPoint* point,
    int action, int junction, LocalTaskExecutionContext* context)
{
    LocalTaskExecResult result = ExecuteLoadAction(
        step, task, point, action, junction);
    if (result == LOCAL_TASK_EXEC_SUCCESS)
    {
        SetRecoveryStatus(LOCAL_TASK_RECOVERY_IDLE);
        return result;
    }
    if (result == LOCAL_TASK_EXEC_STOPPED)
        return result;
    context->target = *point;
    if (result == LOCAL_TASK_EXEC_BLOCKED)
    {
        LocalTaskCondition condition = action == LOCAL_LOAD_PICKUP ?
            LOCAL_TASK_CONDITION_PICKUP : LOCAL_TASK_CONDITION_DROPOFF;
        int expected_hasrack = action == LOCAL_LOAD_PICKUP ? 0 : 1;

        context->pending_reason = action == LOCAL_LOAD_PICKUP ?
            LOCAL_TASK_EXCEPTION_PICKUP_EMPTY :
            LOCAL_TASK_EXCEPTION_DROPOFF_OCCUPIED;
        return WaitForTaskCondition(context, task, condition,
                                    expected_hasrack, point, NULL);
    }
    context->pending_reason = action == LOCAL_LOAD_PICKUP ?
        LOCAL_TASK_EXCEPTION_PICKUP_FAILED :
        LOCAL_TASK_EXCEPTION_DROPOFF_FAILED;
    return WaitForRecoverableResume(context, NULL);
}

// 物理取放货确认完成后才条件提交货位state。提交失败不会回退物理动作，
// 也不会转入人工恢复后重发动作，而是让当前任务失败并停止后续任务。
static LocalTaskExecResult CommitPointState(
    const LocalTaskPoint* point, int expected_state, int new_state,
    const char* pallet_id, const char* action_name)
{
    int actual_state;
    char actual_pallet[LOCAL_TASK_ID_MAX];
    const char* expected_pallet = expected_state == 2 ? pallet_id : "";
    const char* new_pallet = new_state == 2 ? pallet_id : "";

    (void)action_name;

    // Step 1：读取实际绑定，防止用过期的货位状态覆盖现场数据。
    if (!PositionDataGetPointBinding((unsigned int)point->x, (unsigned int)point->y,
                                     (unsigned int)point->z, &actual_state, NULL,
                                     actual_pallet, sizeof(actual_pallet)))
        return LOCAL_TASK_EXEC_FAILED;
    // Step 2：只有状态和托盘号都符合预期，才一次提交新的绑定。
    if (actual_state != expected_state ||
        strcmp(actual_pallet, expected_pallet) != 0 ||
        !PositionDataUpdatePointBinding((unsigned int)point->x,
                                        (unsigned int)point->y,
                                        (unsigned int)point->z,
                                        expected_state, expected_pallet,
                                        new_state, new_pallet))
    {
        LOG_ERROR("[local_task] %s物理动作已完成但货位state提交失败: point=%d/%d/%d, expected=%d, actual=%d",
                  action_name, point->x, point->y, point->z,
                  expected_state, actual_state);
        return LOCAL_TASK_EXEC_FAILED;
    }
    return LOCAL_TASK_EXEC_SUCCESS;
}

// 按进程内四阶段状态机执行；任一阶段异常均立即返回失败，不再等待网页恢复。
static LocalTaskExecResult ExecuteLocalTask(
    const char* task_file, const char* map_file, LocalTaskList* task_list,
    LocalTaskPlan* plan, size_t task_index)
{
    LocalTaskInput* task = &plan->input;
    LocalTaskExecutionContext context;
    LocalTaskExecResult result;

    memset(&context, 0, sizeof(context));
    context.task_index = task_index;
    context.active_task = task;
    context.phase = task->initial_hasrack == 0 ?
                    LOCAL_TASK_PHASE_MOVE_TO_PICKUP :
                    LOCAL_TASK_PHASE_MOVE_TO_DROPOFF;

    while (!g_local_task_stop_requested && context.phase != LOCAL_TASK_PHASE_DONE)
    {
        switch (context.phase)
        {
            case LOCAL_TASK_PHASE_MOVE_TO_PICKUP:
                context.pending_reason = LOCAL_TASK_EXCEPTION_NOT_ARRIVED;
                result = ExecuteMovePhase(1, map_file, &task->pickup, 0,
                                          &plan->to_pickup, &context);
                if (result != LOCAL_TASK_EXEC_SUCCESS)
                    return result;
                if (!AdvanceTaskPhase(task_file, task_list, task_index, 0))
                {
                    PublishTerminalTaskException(&context,
                        LOCAL_TASK_EXCEPTION_DATA_COMMIT_FAILED,
                        LOCAL_TASK_VALIDATION_STORAGE_ERROR);
                    return LOCAL_TASK_EXEC_FAILED;
                }
                context.phase = task->is_move_only ?
                    LOCAL_TASK_PHASE_MOVE_TO_DROPOFF : LOCAL_TASK_PHASE_PICKUP;
                break;

            case LOCAL_TASK_PHASE_PICKUP:
                context.pending_reason = LOCAL_TASK_EXCEPTION_PICKUP_FAILED;
                result = ExecuteLoadPhase(2, task, &task->pickup,
                                          LOCAL_LOAD_PICKUP,
                                          plan->pickup_junction, &context);
                if (result != LOCAL_TASK_EXEC_SUCCESS)
                    return result;
                context.phase = LOCAL_TASK_PHASE_COMMIT_PICKUP;
                break;

            case LOCAL_TASK_PHASE_COMMIT_PICKUP:
                result = CommitPointState(&task->pickup, 2, 0, task->pallet_id, "取货");
                if (result != LOCAL_TASK_EXEC_SUCCESS)
                {
                    PublishTerminalTaskException(&context,
                        LOCAL_TASK_EXCEPTION_DATA_COMMIT_FAILED,
                        LOCAL_TASK_VALIDATION_STORAGE_ERROR);
                    return result;
                }
                if (!AdvanceTaskPhase(task_file, task_list, task_index, 1))
                {
                    PublishTerminalTaskException(&context,
                        LOCAL_TASK_EXCEPTION_DATA_COMMIT_FAILED,
                        LOCAL_TASK_VALIDATION_STORAGE_ERROR);
                    return LOCAL_TASK_EXEC_FAILED;
                }
                context.phase = LOCAL_TASK_PHASE_MOVE_TO_DROPOFF;
                break;

            case LOCAL_TASK_PHASE_MOVE_TO_DROPOFF:
                context.pending_reason = LOCAL_TASK_EXCEPTION_NOT_ARRIVED;
                if (task->is_move_only)
                {
                    result = ExecuteMovePhase(2, map_file, &task->dropoff, 0,
                                              &plan->to_dropoff, &context);
                    if (result != LOCAL_TASK_EXEC_SUCCESS)
                        return result;
                    context.phase = LOCAL_TASK_PHASE_DONE;
                    break;
                }
                result = ExecuteMovePhase(3, map_file, &task->dropoff, 1,
                                          &plan->to_dropoff, &context);
                if (result != LOCAL_TASK_EXEC_SUCCESS)
                    return result;
                if (!AdvanceTaskPhase(task_file, task_list, task_index, 2))
                {
                    PublishTerminalTaskException(&context,
                        LOCAL_TASK_EXCEPTION_DATA_COMMIT_FAILED,
                        LOCAL_TASK_VALIDATION_STORAGE_ERROR);
                    return LOCAL_TASK_EXEC_FAILED;
                }
                context.phase = LOCAL_TASK_PHASE_DROPOFF;
                break;

            case LOCAL_TASK_PHASE_DROPOFF:
                context.pending_reason = LOCAL_TASK_EXCEPTION_DROPOFF_FAILED;
                result = ExecuteLoadPhase(4, task, &task->dropoff,
                                          LOCAL_LOAD_DROPOFF,
                                          plan->dropoff_junction, &context);
                if (result != LOCAL_TASK_EXEC_SUCCESS)
                    return result;
                context.phase = LOCAL_TASK_PHASE_COMMIT_DROPOFF;
                break;

            case LOCAL_TASK_PHASE_COMMIT_DROPOFF:
                result = CommitPointState(&task->dropoff, 0, 2, task->pallet_id, "放货");
                if (result != LOCAL_TASK_EXEC_SUCCESS)
                {
                    PublishTerminalTaskException(&context,
                        LOCAL_TASK_EXCEPTION_DATA_COMMIT_FAILED,
                        LOCAL_TASK_VALIDATION_STORAGE_ERROR);
                    return result;
                }
                context.phase = LOCAL_TASK_PHASE_DONE;
                break;

            case LOCAL_TASK_PHASE_DONE:
                break;
        }
    }
    return context.phase == LOCAL_TASK_PHASE_DONE ?
           LOCAL_TASK_EXEC_SUCCESS : LOCAL_TASK_EXEC_STOPPED;
}

// 完整校验任务CSV，只规划或执行调用方指定的主任务，完成后交回SKU编排。
// 指定任务必须已完成或是表中首条未完成任务，不能跳过残留待办执行后续任务。
// 等待定位就绪后规划；连续非转弯板交接使用本进程电机确认位置。
// 返回0表示指定任务已完成或仅规划成功；-1包括校验、执行失败和停止请求。
int LocalTaskPlanner_RunTaskOnce(const char* task_file, const char* map_file,
                                 const char* parent_task_id)
{
    LocalTaskList task_list;              // 从本地CSV一次性读取的全部待执行任务
    LocalTaskVehicleSnapshot snapshot;    // 某一时刻读取并保存的车辆当前状态
    LocalTaskPlan plan;                   // 当前一条任务生成的取货路径、放货路径及点位信息
    char error[256] = {0};
    size_t first_pending;
    size_t task_index;
    int result = 0;
    int execution_enabled = Task_IsLocalExecutionEnabled();

    if (!parent_task_id || !*parent_task_id)
    {
        LOG_ERROR("[local_task] 未指定当前SKU的主任务号");
        return -1;
    }
    SetRecoveryStatus(LOCAL_TASK_RECOVERY_IDLE);
    memset(&task_list, 0, sizeof(task_list));
    memset(&snapshot, 0, sizeof(snapshot));
    memset(&plan, 0, sizeof(plan));
    // Step 1：先校验整张任务表，确定第一条尚未完成的任务。
    if (!ReadTaskList(task_file, &task_list, error, sizeof(error)))
    {
        LOG_ERROR("[local_task] 读取任务列表失败: %s", error);
        return -1;
    }
    LOG_INFO("[local_task] 任务列表读取完成: count=%lu", (unsigned long)task_list.count);
    if (!ValidateTaskQueue(&task_list, parent_task_id, &first_pending, error, sizeof(error)))
    {
        LOG_ERROR("[local_task] 任务队列状态非法: %s", error);
        FreeTaskList(&task_list);
        return -1;
    }
    for (task_index = 0; task_index < task_list.count; ++task_index)
        if (strcmp(task_list.items[task_index].task_id, parent_task_id) == 0)
            break;
    if (task_index == task_list.count)
    {
        LOG_ERROR("[local_task] 当前SKU的主任务不存在: task_id=%s", parent_task_id);
        FreeTaskList(&task_list);
        return -1;
    }
    if (task_list.items[task_index].task_status == LOCAL_TASK_STATUS_COMPLETED)
    {
        LOG_INFO("[local_task] 主任务已完成，无需再次执行: task_id=%s", parent_task_id);
        FreeTaskList(&task_list);
        return 0;
    }
    if (task_index != first_pending)
    {
        LOG_ERROR("[local_task] 首条未完成任务%s不属于当前SKU任务%s，请核对残留任务",
                  task_list.items[first_pending].task_id, parent_task_id);
        FreeTaskList(&task_list);
        return -1;
    }

    // 同一托盘入库紧接出库时，扫码必须先与上一条真实放货点一致。
    // 这一步发生在任务状态改为执行中之前，避免旧码导致多走一个点位。
    const LocalTaskPoint* expected_handoff = NULL;
    if (first_pending > 0 &&
        task_list.items[first_pending - 1].task_status == LOCAL_TASK_STATUS_COMPLETED &&
        strncmp(task_list.items[first_pending - 1].task_id, "IN", 2) == 0 &&
        strncmp(task_list.items[first_pending].task_id, "OUT", 3) == 0 &&
        strcmp(task_list.items[first_pending - 1].pallet_id,
               task_list.items[first_pending].pallet_id) == 0)
        expected_handoff = &task_list.items[first_pending - 1].dropoff;
    if (!WaitForVehicleReady(&snapshot, expected_handoff))
    {
        FreeTaskList(&task_list);
        return -1;
    }

    // Step 2：仅规划模式只计算指定任务的路径，不下发动作或修改任务状态。
    if (!execution_enabled)
    {
        LocalTaskPlanResult plan_result = PlanTaskWithSnapshot(
            map_file, &task_list.items[first_pending], &snapshot, &plan);
        if (plan_result != LOCAL_TASK_PLAN_SUCCESS)
        {
            LOG_ERROR("[local_task] 仅规划模式未生成路径: task_id=%s, result=%s",
                      task_list.items[first_pending].task_id,
                      plan_result == LOCAL_TASK_PLAN_BLOCKED ? "BLOCKED" : "FAILED");
            FreeLocalTaskPlan(&plan);
            FreeTaskList(&task_list);
            return -1;
        }
        LOG_WARN("[local_task] PLAN SUCCESS: task_id=%s, local_task_execute_enable=0, 仅规划当前主任务",
                 task_list.items[first_pending].task_id);
        FreeLocalTaskPlan(&plan);
        FreeTaskList(&task_list);
        return 0;
    }

    // Step 3：只执行当前主任务；即使恢复时追加了任务，也须交回SKU编排后再选择。
    do
    {
        LocalTaskInput task_snapshot = task_list.items[task_index];
        const LocalTaskInput* task = &task_snapshot;
        LocalTaskExecResult exec_result = LOCAL_TASK_EXEC_FAILED;
        LocalTaskPlanResult plan_result;
        int completed_dropoff_junction = 1;

        // 先持久化执行中，A/B条件阻塞期间始终保留该状态。
        if (!UpdateTaskStatus(task_file, &task_list, task_index,
                              LOCAL_TASK_STATUS_PENDING, LOCAL_TASK_STATUS_RUNNING))
        {
            LOG_ERROR("[local_task] 无法将任务标记为执行中，未下发动作: task_id=%s",
                      task->task_id);
            FreeLocalTaskPlan(&plan);
            result = -1;
            break;
        }
        task_snapshot.task_status = LOCAL_TASK_STATUS_RUNNING;

        memset(&plan, 0, sizeof(plan));
        plan_result = PlanTaskWithSnapshot(map_file, task, &snapshot, &plan);
        if (plan_result != LOCAL_TASK_PLAN_SUCCESS)
        {
            LocalTaskExecutionContext blocked_context;

            FreeLocalTaskPlan(&plan);
            memset(&blocked_context, 0, sizeof(blocked_context));
            blocked_context.task_index = task_index;
            blocked_context.phase = LOCAL_TASK_PHASE_MOVE_TO_PICKUP;
            blocked_context.active_task = &task_snapshot;
            blocked_context.pending_reason = plan_result == LOCAL_TASK_PLAN_FAILED ?
                LOCAL_TASK_EXCEPTION_NO_PATH : LOCAL_TASK_EXCEPTION_PICKUP_EMPTY;
            if (plan_result == LOCAL_TASK_PLAN_BLOCKED)
            {
                int pickup_state = -1;
                int dropoff_state = -1;
                int pickup_junction = 0;
                int dropoff_junction = 0;
                char state_error[128] = {0};
                if (ReadTaskPointStates(map_file, task, &pickup_state, &dropoff_state,
                                        &pickup_junction, &dropoff_junction, NULL,
                                        state_error, sizeof(state_error)) &&
                    pickup_state == 2 && !PointsEqual(&task->pickup, &task->dropoff))
                    blocked_context.pending_reason =
                        LOCAL_TASK_EXCEPTION_DROPOFF_OCCUPIED;
            }
            WaitForTaskCondition(&blocked_context, task,
                                 LOCAL_TASK_CONDITION_PREFLIGHT,
                                 task->initial_hasrack, NULL, &snapshot);
            result = -1;
            if (!UpdateTaskStatus(task_file, &task_list, task_index,
                                  LOCAL_TASK_STATUS_RUNNING, LOCAL_TASK_STATUS_FAILED))
                LOG_ERROR("[local_task] 规划/阻塞退出后任务状态写回失败: task_id=%s",
                          task->task_id);
            break;
        }

        LOG_WARN("[local_task] PLAN SUCCESS: task_id=%s, queue=%lu/%lu, 开始真实执行",
                 task->task_id, (unsigned long)(task_index + 1), (unsigned long)task_list.count);

        // 新任务开始后，上一任务的非转弯板交接记录不得再作为定位依据。
        g_confirmed_nonjunction_handoff.valid = 0;
        completed_dropoff_junction = plan.dropoff_junction;
        exec_result = ExecuteLocalTask(task_file, map_file, &task_list,
                                       &plan, task_index);
        result = exec_result == LOCAL_TASK_EXEC_SUCCESS ? 0 : -1;
        FreeLocalTaskPlan(&plan);
        if (result != 0)
        {
            if (!UpdateTaskStatus(task_file, &task_list, task_index,
                                  LOCAL_TASK_STATUS_RUNNING, LOCAL_TASK_STATUS_FAILED))
                LOG_ERROR("[local_task] 执行失败且任务状态写回失败: task_id=%s",
                          task->task_id);
            LOG_ERROR("[local_task] TASK %s: task_id=%s, queue=%lu/%lu, 已停止后续任务",
                      exec_result == LOCAL_TASK_EXEC_STOPPED ? "STOPPED" : "FAILED",
                      task->task_id, (unsigned long)(task_index + 1),
                      (unsigned long)task_list.count);
            break;
        }
        if (!UpdateTaskStatus(task_file, &task_list, task_index,
                              LOCAL_TASK_STATUS_RUNNING, LOCAL_TASK_STATUS_COMPLETED))
        {
            LOG_ERROR("[local_task] 动作已完成但任务完成状态写回失败: task_id=%s, 已停止后续任务",
                      task->task_id);
            result = -1;
            break;
        }
        if (completed_dropoff_junction == 0)
        {
            LocalTaskVehicleSnapshot completed_snapshot = {0};
            CaptureExecutionSnapshot(&completed_snapshot);
            // 只有本进程确认放货成功、车辆空载且仍停在终点时才允许免扫码交接。
            if (completed_snapshot.position.x == task->dropoff.x &&
                completed_snapshot.position.y == task->dropoff.y &&
                completed_snapshot.position.z == task->dropoff.z &&
                completed_snapshot.run_begin == order_stop &&
                completed_snapshot.task_result == 0 && completed_snapshot.hasrack == 0)
            {
                g_confirmed_nonjunction_handoff.point = task->dropoff;
                g_confirmed_nonjunction_handoff.action_generation =
                    completed_snapshot.action_generation;
                g_confirmed_nonjunction_handoff.valid = 1;
            }
        }
        LOG_WARN("[local_task] TASK SUCCESS: task_id=%s, queue=%lu/%lu",
                 task->task_id, (unsigned long)(task_index + 1),
                 (unsigned long)task_list.count);
    } while (0);

    FreeTaskList(&task_list);
    return result;
}

// 请求线程停止等待和后续下发。
// 该接口不发送急停，也不取消已经下发给电机的动作，
// 正在执行的点段或顶升动作会继续运行到自然结束。
void LocalTaskPlanner_RequestStop(void)
{
    g_local_task_stop_requested = 1;
}
