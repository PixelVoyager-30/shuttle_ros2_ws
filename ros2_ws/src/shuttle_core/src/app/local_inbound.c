/**
 * @file local_inbound.c
 * @brief 单层本地入库与出库业务编排模块
 *
 * 单层阶段没有提升机，也没有上位任务系统，任务由本模块从人工维护的SKU表生成。
 * SKU每托盘一行；清空已存储行的终点发起出库，出库完成后删除该行。
 * 入库时选择最近的可达空货位；出库时核对指定货位绑定，将托盘送到1/1/1。
 * 两种业务均生成四个子任务。车辆路径和取放动作由LocalTaskPlanner负责；
 * 本模块管理分配、建任务、三表核对及最终状态回写。
 */

#include "local_inbound.h"

#include <errno.h>
#include <limits.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

// RK3588 上直接使用 POSIX 文件接口进行原子落盘
extern int fileno(FILE* stream);
extern int fsync(int fd);
#define LOCAL_INBOUND_FILENO(fp) fileno(fp)
#define LOCAL_INBOUND_FSYNC(fd) fsync(fd)
#define LOCAL_INBOUND_RENAME(from, to) rename((from), (to))

#include "local_task_planner.h"
#include "local_storage_policy.h"
#include "position_data_store.h"
#include "recovery_planner.h"
#include "task_mode.h"
#include "../common/csv_utils.h"
#include "../common/log.h"

#define LOCAL_INBOUND_MAX_SKUS 256
#define LOCAL_INBOUND_MAX_TASK_ROWS 1024
#define LOCAL_INBOUND_MAX_MAP_POINTS 512
#define LOCAL_INBOUND_LINE_MAX 768
#define LOCAL_INBOUND_TEXT_MAX 64
#define LOCAL_INBOUND_POINT_MAX 24

#define SKU_HEADER \
    "pallet_id,cargo_type,start_point,current_segment,status,target_point,task_id,error_code"
#define BUSINESS_TASK_HEADER \
    "task_id,parent_task_id,pallet_id,device,task_type,task_category,sequence_no,start_point,target_point,status,retry_count,error_code"

#define SKU_PENDING "0"    // 0：未分配
#define SKU_ALLOCATED "1"  // 1：已分配
#define SKU_RUNNING "执行中"
#define SKU_STORED "已存储"
#define SKU_FAILED "失败"
#define SKU_SEGMENT_MOVE "移动"
#define OUTBOUND_POINT "1/1/1"

#define TASK_PENDING "未完成"
#define TASK_RUNNING "执行中"
#define TASK_COMPLETED "已完成"
#define TASK_FAILED "失败"

typedef struct
{
    int x;
    int y;
    int z;
} InboundPoint;

typedef struct
{
    char pallet_id[LOCAL_INBOUND_TEXT_MAX];
    char cargo_type[LOCAL_INBOUND_TEXT_MAX];
    char start_point[LOCAL_INBOUND_POINT_MAX];
    char target_point[LOCAL_INBOUND_POINT_MAX];
    char current_segment[LOCAL_INBOUND_TEXT_MAX];
    char status[LOCAL_INBOUND_TEXT_MAX];
    char task_id[LOCAL_INBOUND_TEXT_MAX];
    char error_code[LOCAL_INBOUND_TEXT_MAX];
} SkuRow;

typedef struct
{
    SkuRow rows[LOCAL_INBOUND_MAX_SKUS];
    size_t count;
} SkuTable;

typedef struct
{
    char task_id[LOCAL_INBOUND_TEXT_MAX];
    char parent_task_id[LOCAL_INBOUND_TEXT_MAX];
    char pallet_id[LOCAL_INBOUND_TEXT_MAX];
    char device[LOCAL_INBOUND_TEXT_MAX];
    char task_type[LOCAL_INBOUND_TEXT_MAX];
    char task_category[LOCAL_INBOUND_TEXT_MAX];
    int sequence_no;
    char start_point[LOCAL_INBOUND_POINT_MAX];
    char target_point[LOCAL_INBOUND_POINT_MAX];
    char status[LOCAL_INBOUND_TEXT_MAX];
    int retry_count;
    char error_code[LOCAL_INBOUND_TEXT_MAX];
} BusinessTaskRow;

typedef struct
{
    BusinessTaskRow rows[LOCAL_INBOUND_MAX_TASK_ROWS];
    size_t count;
} BusinessTaskTable;

typedef struct
{
    InboundPoint point;
    int state;
    int junction;
    int location;
} MapPoint;

// 复制字符串，放不下就算失败；memmove允许源和目标相同或重叠。
static int CopyText(char* destination, size_t size, const char* source)
{
    size_t length;
    if (!destination || size == 0 || !source)
        return 0;
    length = strlen(source);
    if (length >= size)
        return 0;
    memmove(destination, source, length + 1);
    return 1;
}

// 检查字段里有没有逗号和换行，有的话写进CSV会把表格式冲乱。
static int TextIsSafeCsvField(const char* text)
{
    return text && strchr(text, ',') == NULL && strchr(text, '\r') == NULL &&
           strchr(text, '\n') == NULL;
}

// 把"x/y/z"解析成坐标，三个值都必须在1~255之间，多余字符算非法。
static int ParsePoint(const char* text, InboundPoint* point)
{
    char tail;
    if (!text || !*text || !point)
        return 0;
    return sscanf(text, "%d/%d/%d%c", &point->x, &point->y, &point->z, &tail) == 3 &&
           point->x > 0 && point->x <= UCHAR_MAX &&
           point->y > 0 && point->y <= UCHAR_MAX &&
           point->z > 0 && point->z <= UCHAR_MAX;
}

// 把坐标拼成"x/y/z"字符串，缓冲区不够就算失败。
static int FormatPoint(char* output, size_t size, const InboundPoint* point)
{
    int written;
    if (!output || size == 0 || !point)
        return 0;
    written = snprintf(output, size, "%d/%d/%d", point->x, point->y, point->z);
    return written >= 0 && (size_t)written < size;
}

// 判断两个坐标是不是同一个点。
static int PointsEqual(const InboundPoint* left, const InboundPoint* right)
{
    return left && right && left->x == right->x && left->y == right->y &&
           left->z == right->z;
}

// 按x、y、z顺序比大小。选货位时距离相同就用它定先后，保证每次结果一样。
static int PointLess(const InboundPoint* left, const InboundPoint* right)
{
    if (left->x != right->x) return left->x < right->x;
    if (left->y != right->y) return left->y < right->y;
    return left->z < right->z;
}

// 刷新并同步文件内容，无论成功与否都关闭文件；不负责后续替换的目录同步。
static int FlushSyncAndClose(FILE* fp)
{
    int synced = fflush(fp) == 0 && LOCAL_INBOUND_FSYNC(LOCAL_INBOUND_FILENO(fp)) == 0;
    int closed = fclose(fp) == 0;
    return synced && closed;
}

// 先写临时文件再改名替换正式CSV，避免别人读到只写了一半的表。
static int LocalInboundReplaceFile(const char* path, const char* temporary_path)
{
    if (LOCAL_INBOUND_RENAME(temporary_path, path) == 0)
        return 1;
    remove(temporary_path);
    return 0;
}

// 读取时兼容中文状态；内存和落盘统一使用0/1表示未分配/已分配。
// 未分配(0) → 已分配(1) → 执行中 → 已存储
//                               ↘ 失败

static const char* NormalizeSkuStatus(const char* status)
{
    if (!status)
        return NULL;
    if (strcmp(status, SKU_PENDING) == 0 || strcmp(status, "未分配") == 0 ||
        strcmp(status, "待分配") == 0)
        return SKU_PENDING;
    if (strcmp(status, SKU_ALLOCATED) == 0 || strcmp(status, "已分配") == 0)
        return SKU_ALLOCATED;
    if (strcmp(status, SKU_RUNNING) == 0)
        return SKU_RUNNING;
    if (strcmp(status, SKU_STORED) == 0)
        return SKU_STORED;
    if (strcmp(status, SKU_FAILED) == 0)
        return SKU_FAILED;
    return NULL;
}

// 判断子任务状态是否为表单支持的四种值。
static int IsTaskStatus(const char* status)
{
    return status &&
        (strcmp(status, TASK_PENDING) == 0 || strcmp(status, TASK_RUNNING) == 0 ||
         strcmp(status, TASK_COMPLETED) == 0 || strcmp(status, TASK_FAILED) == 0);
}

// 读整张SKU表到内存，任何一行不合法就整表读取失败，并通过error返回原因。
static int ReadSkuTable(const char* path, SkuTable* table, char* error, size_t error_size)
{
    FILE* fp;
    char line[LOCAL_INBOUND_LINE_MAX];
    size_t index;

    // Step 1：打开SKU表并校验固定表头。
    if (!path || !table)
        return 0;
    memset(table, 0, sizeof(*table));
    fp = fopen(path, "r");
    if (!fp)
    {
        snprintf(error, error_size, "无法打开SKU表: %s", path);
        return 0;
    }
    if (!fgets(line, sizeof(line), fp))
    {
        snprintf(error, error_size, "SKU表为空");
        fclose(fp);
        return 0;
    }
    line[strcspn(line, "\r\n")] = '\0';
    if (strcmp(line, SKU_HEADER) != 0)
    {
        snprintf(error, error_size, "SKU表头不匹配");
        fclose(fp);
        return 0;
    }

    // Step 2：按表头顺序读取每一行，并检查必填字段。
    while (fgets(line, sizeof(line), fp))
    {
        char* fields[9];
        const char* normalized_status;
        int count;
        SkuRow* row;
        InboundPoint start;

        if (line[0] == '\r' || line[0] == '\n' || line[0] == '\0')
            continue;
        if (table->count >= LOCAL_INBOUND_MAX_SKUS)
        {
            snprintf(error, error_size, "SKU记录超过上限");
            fclose(fp);
            return 0;
        }
        count = CsvSplitLine(line, fields, 9);
        // 人工录入可省略末尾空的task_id/error_code，其他字段仍须完整。
        if (count < 6 || count > 8)
        {
            snprintf(error, error_size, "SKU表字段数量错误");
            fclose(fp);
            return 0;
        }
        if (count < 7) fields[6] = "";
        if (count < 8) fields[7] = "";
        row = &table->rows[table->count];
        normalized_status = NormalizeSkuStatus(fields[4]);
        if (!fields[0][0] || !fields[1][0] ||
            !ParsePoint(fields[2], &start) ||
            !normalized_status ||
            !CopyText(row->pallet_id, sizeof(row->pallet_id), fields[0]) ||
            !CopyText(row->cargo_type, sizeof(row->cargo_type), fields[1]) ||
            !CopyText(row->start_point, sizeof(row->start_point), fields[2]) ||
            !CopyText(row->current_segment, sizeof(row->current_segment), fields[3]) ||
            !CopyText(row->status, sizeof(row->status), normalized_status) ||
            !CopyText(row->target_point, sizeof(row->target_point), fields[5]) ||
            !CopyText(row->task_id, sizeof(row->task_id), fields[6]) ||
            !CopyText(row->error_code, sizeof(row->error_code), fields[7]))
        {
            snprintf(error, error_size, "SKU表数据非法或字段过长");
            fclose(fp);
            return 0;
        }
        if (!TextIsSafeCsvField(row->pallet_id) || !TextIsSafeCsvField(row->cargo_type))
        {
            snprintf(error, error_size, "SKU字段不能包含逗号或换行");
            fclose(fp);
            return 0;
        }
        // Step 3：待入库行不能有终点；空车移动行需填写合法终点；已存储行可清空终点发起出库。
        if (strcmp(row->status, SKU_PENDING) == 0)
        {
            if (strcmp(row->current_segment, "入库点") == 0)
            {
                if (row->target_point[0] || row->task_id[0])
                {
                    snprintf(error, error_size, "未分配入库SKU不能提前填写终点或任务号");
                    fclose(fp);
                    return 0;
                }
            }
            else if (strcmp(row->current_segment, SKU_SEGMENT_MOVE) == 0)
            {
                InboundPoint move_target;
                if (!ParsePoint(row->target_point, &move_target) || row->task_id[0])
                {
                    snprintf(error, error_size, "未分配移动任务必须填写合法终点且任务号留空");
                    fclose(fp);
                    return 0;
                }
            }
            else
            {
                snprintf(error, error_size, "未分配SKU的位置段必须是“入库点”或“移动”");
                fclose(fp);
                return 0;
            }
        }
        else if (strcmp(row->status, SKU_STORED) == 0)
        {
            if (strncmp(row->task_id, "IN", 2) != 0 ||
                strcmp(row->current_segment, "货位") != 0 ||
                (row->target_point[0] && !ParsePoint(row->target_point, &start)))
            {
                snprintf(error, error_size, "已存储SKU的任务号、位置段或终点非法");
                fclose(fp);
                return 0;
            }
        }
        else if (strcmp(row->status, SKU_FAILED) != 0 &&
                 (!ParsePoint(row->target_point, &start) || !row->task_id[0]))
        {
            snprintf(error, error_size, "非未分配SKU缺少终点或任务号");
            fclose(fp);
            return 0;
        }
        // Step 4：同一个托盘在SKU表中只能出现一次。
        for (index = 0; index < table->count; ++index)
        {
            if (strcmp(table->rows[index].pallet_id, row->pallet_id) == 0)
            {
                snprintf(error, error_size, "SKU表每个托盘只能有一行: %s", row->pallet_id);
                fclose(fp);
                return 0;
            }
        }
        ++table->count;
    }
    if (ferror(fp) || fclose(fp) != 0)
    {
        snprintf(error, error_size, "读取SKU表失败");
        return 0;
    }
    return 1;
}

// 把SKU表写入临时文件，写完整后替换正式文件。
static int WriteSkuTable(const char* path, const SkuTable* table)
{
    FILE* fp;
    char temporary_path[PATH_MAX];
    size_t index;

    // Step 1：先将表头和所有SKU记录写入临时文件。
    if (snprintf(temporary_path, sizeof(temporary_path), "%s.tmp", path) >=
        (int)sizeof(temporary_path))
        return 0;
    fp = fopen(temporary_path, "w");
    if (!fp)
        return 0;
    if (fprintf(fp, "%s\n", SKU_HEADER) < 0)
        goto failed;
    for (index = 0; index < table->count; ++index)
    {
        const SkuRow* row = &table->rows[index];
        if (fprintf(fp, "%s,%s,%s,%s,%s,%s,%s,%s\n",
                    row->pallet_id, row->cargo_type, row->start_point,
                    row->current_segment, row->status, row->target_point,
                    row->task_id, row->error_code) < 0)
            goto failed;
    }
    // Step 2：写入磁盘后替换正式表；失败时保留原表。
    if (!FlushSyncAndClose(fp))
    {
        fp = NULL;
        goto failed;
    }
    fp = NULL;
    return LocalInboundReplaceFile(path, temporary_path);

failed:
    if (fp) fclose(fp);
    remove(temporary_path);
    return 0;
}

// 判断两份SKU记录是否完全一致，避免覆盖人工刚刚修改的当前托盘。
static int SkuRowsEqual(const SkuRow* left, const SkuRow* right)
{
    return left && right &&
        strcmp(left->pallet_id, right->pallet_id) == 0 &&
        strcmp(left->cargo_type, right->cargo_type) == 0 &&
        strcmp(left->start_point, right->start_point) == 0 &&
        strcmp(left->current_segment, right->current_segment) == 0 &&
        strcmp(left->status, right->status) == 0 &&
        strcmp(left->target_point, right->target_point) == 0 &&
        strcmp(left->task_id, right->task_id) == 0 &&
        strcmp(left->error_code, right->error_code) == 0;
}

// 重新读取最新SKU表，只修改当前托盘的一行。
// 这样可保留其他SKU的最新修改，避免用任务开始时读到的旧表覆盖整张表。
// 当前没有文件锁，重读与保存之间发生的外部修改仍可能被覆盖。
static int ReplaceLatestSkuRow(const char* path, const SkuRow* expected,
                               const SkuRow* replacement, int remove_row)
{
    SkuTable latest;
    char error[256] = {0};
    size_t index;

    // Step 1：读取磁盘上的最新表，并按托盘号找到原记录。
    if (!ReadSkuTable(path, &latest, error, sizeof(error)))
    {
        LOG_ERROR("[local_inbound] 写回SKU前重读失败: %s", error);
        return 0;
    }
    for (index = 0; index < latest.count; ++index)
        if (strcmp(latest.rows[index].pallet_id, expected->pallet_id) == 0)
            break;
    if (index == latest.count || !SkuRowsEqual(&latest.rows[index], expected))
    {
        LOG_ERROR("[local_inbound] SKU记录已被外部修改，拒绝覆盖: pallet=%s task=%s",
                  expected->pallet_id, expected->task_id);
        return 0;
    }

    // Step 2：在刚读到的SKU表中只替换或删除当前托盘，再将整张表写回文件。
    if (remove_row)
    {
        memmove(&latest.rows[index], &latest.rows[index + 1],
                (latest.count - index - 1) * sizeof(latest.rows[0]));
        --latest.count;
    }
    else
    {
        if (!replacement)
            return 0;
        latest.rows[index] = *replacement;
    }
    return WriteSkuTable(path, &latest);
}

// 读取任务表；表头或任意任务行不合法时返回失败。
static int ReadBusinessTasks(const char* path, BusinessTaskTable* table)
{
    FILE* fp;
    char line[LOCAL_INBOUND_LINE_MAX];

    // Step 1：检查任务表头是否与当前格式一致（文件尚未创建时视为空表）。
    memset(table, 0, sizeof(*table));
    fp = fopen(path, "r");
    if (!fp)
        return errno == ENOENT ? 1 : 0;
    if (!fgets(line, sizeof(line), fp))
    {
        fclose(fp);
        return 0;
    }
    line[strcspn(line, "\r\n")] = '\0';
    if (strcmp(line, BUSINESS_TASK_HEADER) != 0)
    {
        fclose(fp);
        return 0;
    }
    // Step 2：逐行读取子任务，字段数量或状态不合法就停止。
    while (fgets(line, sizeof(line), fp))
    {
        char* fields[13];
        int count;
        BusinessTaskRow* row;
        if (line[0] == '\r' || line[0] == '\n' || line[0] == '\0')
            continue;
        if (table->count >= LOCAL_INBOUND_MAX_TASK_ROWS)
        {
            fclose(fp);
            return 0;
        }
        count = CsvSplitLine(line, fields, 13);
        if (count != 12)
        {
            fclose(fp);
            return 0;
        }
        row = &table->rows[table->count];
        if (!fields[0][0] || !fields[1][0] || !fields[2][0] ||
            !CsvParseInt(fields[6], &row->sequence_no) ||
            !IsTaskStatus(fields[9]) || !CsvParseInt(fields[10], &row->retry_count) ||
            !CopyText(row->task_id, sizeof(row->task_id), fields[0]) ||
            !CopyText(row->parent_task_id, sizeof(row->parent_task_id), fields[1]) ||
            !CopyText(row->pallet_id, sizeof(row->pallet_id), fields[2]) ||
            !CopyText(row->device, sizeof(row->device), fields[3]) ||
            !CopyText(row->task_type, sizeof(row->task_type), fields[4]) ||
            !CopyText(row->task_category, sizeof(row->task_category), fields[5]) ||
            !CopyText(row->start_point, sizeof(row->start_point), fields[7]) ||
            !CopyText(row->target_point, sizeof(row->target_point), fields[8]) ||
            !CopyText(row->status, sizeof(row->status), fields[9]) ||
            !CopyText(row->error_code, sizeof(row->error_code), fields[11]))
        {
            fclose(fp);
            return 0;
        }
        ++table->count;
    }
    if (ferror(fp) || fclose(fp) != 0)
        return 0;
    return 1;
}

// 将任务表写入临时文件，再替换正式文件。
static int WriteBusinessTasks(const char* path, const BusinessTaskTable* table)
{
    FILE* fp;
    char temporary_path[PATH_MAX];
    size_t index;

    // Step 1：将全部子任务写入临时文件。
    if (snprintf(temporary_path, sizeof(temporary_path), "%s.tmp", path) >=
        (int)sizeof(temporary_path))
        return 0;
    fp = fopen(temporary_path, "w");
    if (!fp)
        return 0;
    if (fprintf(fp, "%s\n", BUSINESS_TASK_HEADER) < 0)
        goto failed;
    for (index = 0; index < table->count; ++index)
    {
        const BusinessTaskRow* row = &table->rows[index];
        if (fprintf(fp, "%s,%s,%s,%s,%s,%s,%d,%s,%s,%s,%d,%s\n",
                    row->task_id, row->parent_task_id, row->pallet_id,
                    row->device, row->task_type, row->task_category,
                    row->sequence_no, row->start_point, row->target_point,
                    row->status, row->retry_count, row->error_code) < 0)
            goto failed;
    }
    // Step 2：写入磁盘后替换正式任务表。
    if (!FlushSyncAndClose(fp))
    {
        fp = NULL;
        goto failed;
    }
    fp = NULL;
    return LocalInboundReplaceFile(path, temporary_path);

failed:
    if (fp) fclose(fp);
    remove(temporary_path);
    return 0;
}

// 给一个主任务建子任务（IN/OUT 为 4 条，MOV 空车移动为 2 条）；已完整存在时直接复用。
// task_data.csv也是规划器的唯一任务来源。
static int EnsureBusinessTaskRows(const char* path, const SkuRow* sku)
{
    static const char* categories[4] = {"移动", "取货", "移动", "放货"};
    BusinessTaskTable table;
    size_t index;
    int found = 0;
    int is_move = LocalStorage_IsMoveOnlyTask(sku->task_id);
    int expected_rows = is_move ? 2 : 4;
    InboundPoint start;
    InboundPoint target;

    if (!ParsePoint(sku->start_point, &start) ||
        !ParsePoint(sku->target_point, &target))
        return 0;

    if (is_move)
    {
        // 空车移动允许停在同层任意合法地图点（含转弯板、通道、交接点），不检查储位约束。
        if (start.z != target.z)
            return 0;
    }
    else
    {
        // 已分配入/出库SKU也会进入这里复用或重建四步任务，必须先检查交接点与数据库 location=1 约束，
        // 避免旧分配或手工编辑绕过 ChooseNearestStorage 规则；OUT 仍可向交接点卸货。
        int target_location = 0;
        if (!LocalStorage_CanDropByPolicy(sku->task_id, target.x, target.y, target.z))
            return 0;
        if (!(LocalStorage_IsOutboundTask(sku->task_id) &&
              LocalTaskConfig_IsHandoverPoint(target.x, target.y, target.z)))
        {
            if (!PositionDataGetPointLocation((unsigned int)target.x,
                                              (unsigned int)target.y,
                                              (unsigned int)target.z,
                                              &target_location) ||
                !LocalStorage_CanDrop(sku->task_id, target.x, target.y, target.z,
                                      target_location))
                return 0;
        }
    }

    // Step 1：数量正好匹配就直接返回；一条没有才新建，数量不对不敢乱补。
    if (!ReadBusinessTasks(path, &table))
        return 0;
    for (index = 0; index < table.count; ++index)
        if (strcmp(table.rows[index].parent_task_id, sku->task_id) == 0)
            ++found;
    if (found == expected_rows)
        return 1;
    if (found != 0 || table.count + (size_t)expected_rows > LOCAL_INBOUND_MAX_TASK_ROWS)
        return 0;

    // Step 2：MOV 建 2 条空车移动子任务（AUTO->A、A->B）；IN/OUT 建 4 条取放货子任务。
    for (index = 0; index < (size_t)expected_rows; ++index)
    {
        BusinessTaskRow* row = &table.rows[table.count++];
        char suffix[8];
        memset(row, 0, sizeof(*row));
        if (strlen(sku->task_id) + 3 >= sizeof(row->task_id))
            return 0;
        snprintf(suffix, sizeof(suffix), "-%02u", (unsigned int)(index + 1));
        CopyText(row->task_id, sizeof(row->task_id), sku->task_id);
        strcat(row->task_id, suffix);
        CopyText(row->parent_task_id, sizeof(row->parent_task_id), sku->task_id);
        CopyText(row->pallet_id, sizeof(row->pallet_id), sku->pallet_id);
        CopyText(row->device, sizeof(row->device), "穿梭板");
        CopyText(row->task_type, sizeof(row->task_type),
                 is_move ? "移动" : (strncmp(sku->task_id, "OUT", 3) == 0 ? "出库" : "入库"));
        CopyText(row->task_category, sizeof(row->task_category),
                 is_move ? "移动" : categories[index]);
        row->sequence_no = (int)index + 1;
        // 每条子任务各自记录起点和终点，方便在业务表里查。
        if (is_move)
        {
            if (index == 0)
            {
                CopyText(row->start_point, sizeof(row->start_point), "AUTO");
                CopyText(row->target_point, sizeof(row->target_point), sku->start_point);
            }
            else
            {
                CopyText(row->start_point, sizeof(row->start_point), sku->start_point);
                CopyText(row->target_point, sizeof(row->target_point), sku->target_point);
            }
        }
        else if (index == 0)
        {
            CopyText(row->start_point, sizeof(row->start_point), "AUTO");
            CopyText(row->target_point, sizeof(row->target_point), sku->start_point);
        }
        else if (index == 1)
        {
            CopyText(row->start_point, sizeof(row->start_point), sku->start_point);
            CopyText(row->target_point, sizeof(row->target_point), sku->start_point);
        }
        else if (index == 2)
        {
            CopyText(row->start_point, sizeof(row->start_point), sku->start_point);
            CopyText(row->target_point, sizeof(row->target_point), sku->target_point);
        }
        else
        {
            CopyText(row->start_point, sizeof(row->start_point), sku->target_point);
            CopyText(row->target_point, sizeof(row->target_point), sku->target_point);
        }
        CopyText(row->status, sizeof(row->status), TASK_PENDING);
    }
    return WriteBusinessTasks(path, &table);
}

// 把子任务状态合成主任务状态（MOV 为 2 条，IN/OUT 为 4 条），供上层判断执行、完成还是失败。
static int GetBusinessTaskStatus(const char* path, const char* parent_task_id,
                                 char* status, size_t status_size)
{
    BusinessTaskTable table;
    int expected_children = LocalStorage_IsMoveOnlyTask(parent_task_id) ? 2 : 4;
    int seen[4] = {0};
    int completed = 0;
    int running = 0;
    int failed = 0;
    size_t index;

    if (!ReadBusinessTasks(path, &table))
        return 0;
    // 找出这个主任务下的子任务，序号必须是 1..expected_children 且不重复。
    for (index = 0; index < table.count; ++index)
    {
        const BusinessTaskRow* row = &table.rows[index];
        int child;
        if (strcmp(row->parent_task_id, parent_task_id) != 0)
            continue;
        child = row->sequence_no - 1;
        if (child < 0 || child >= expected_children || seen[child])
            return 0;
        seen[child] = 1;
        if (strcmp(row->status, TASK_COMPLETED) == 0) ++completed;
        else if (strcmp(row->status, TASK_RUNNING) == 0) ++running;
        else if (strcmp(row->status, TASK_FAILED) == 0) ++failed;
        else if (strcmp(row->status, TASK_PENDING) != 0) return 0;
    }
    for (int i = 0; i < expected_children; ++i)
        if (!seen[i])
            return 0;
    // 有失败就算失败；全部完成才算完成；否则是执行中或待执行。
    if (failed > 0)
        return failed == 1 && CopyText(status, status_size, TASK_FAILED);
    if (completed == expected_children)
        return CopyText(status, status_size, TASK_COMPLETED);
    if (running > 0 || completed > 0)
        return running <= 1 && CopyText(status, status_size, TASK_RUNNING);
    return CopyText(status, status_size, TASK_PENDING);
}

// 从已完成的入库任务中取得实际放货点，供同托盘出库使用。
static int GetCompletedInboundTarget(const char* task_file, const SkuRow* sku,
                                     char* target, size_t target_size)
{
    BusinessTaskTable tasks;
    char status[LOCAL_INBOUND_TEXT_MAX];
    size_t index;
    int found = 0;
    InboundPoint point;

    // Step 1：原入库任务的四个子任务必须全部完成。
    if (strncmp(sku->task_id, "IN", 2) != 0 ||
        !GetBusinessTaskStatus(task_file, sku->task_id, status, sizeof(status)) ||
        strcmp(status, TASK_COMPLETED) != 0 || !ReadBusinessTasks(task_file, &tasks))
        return 0;
    // Step 2：找到唯一的放货子任务，读取它记录的目标点。
    for (index = 0; index < tasks.count; ++index)
    {
        const BusinessTaskRow* row = &tasks.rows[index];
        if (strcmp(row->parent_task_id, sku->task_id) != 0 || row->sequence_no != 4)
            continue;
        if (found++ || strcmp(row->pallet_id, sku->pallet_id) != 0 ||
            strcmp(row->task_type, "入库") != 0 ||
            strcmp(row->task_category, "放货") != 0 ||
            !ParsePoint(row->target_point, &point) ||
            !CopyText(target, target_size, row->target_point))
            return 0;
    }
    return found == 1;
}

// 在表头里按列名找列号，找不到返回-1。地图表的列顺序因此可以变。
static int FindColumn(char** fields, int count, const char* name)
{
    int index;
    for (index = 0; index < count; ++index)
        if (strcmp(fields[index], name) == 0)
            return index;
    return -1;
}

// 读取地图点位、占用状态和转弯板标记，用于筛选入库货位。
static int ReadMapPoints(const char* path, MapPoint* points, size_t* count)
{
    FILE* fp;
    char line[LOCAL_INBOUND_LINE_MAX];
    char* header_fields[10];
    int header_count;
    int xyz_col;
    int state_col;
    int junction_col;
    int location_col;

    *count = 0;
    fp = fopen(path, "r");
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
    // 地图列顺序可变，按列名找到需要的字段；location 为可选列（旧 5/6/7 列默认按 !junction 推算）。
    header_count = CsvSplitLine(line, header_fields, 10);
    xyz_col = FindColumn(header_fields, header_count, "xyz");
    state_col = FindColumn(header_fields, header_count, "state");
    junction_col = FindColumn(header_fields, header_count, "junction");
    location_col = FindColumn(header_fields, header_count, "location");
    if (xyz_col < 0 || state_col < 0 || junction_col < 0)
    {
        fclose(fp);
        return 0;
    }
    while (fgets(line, sizeof(line), fp))
    {
        char* fields[10];
        int field_count;
        MapPoint* point;
        if (line[0] == '\r' || line[0] == '\n' || line[0] == '\0')
            continue;
        if (*count >= LOCAL_INBOUND_MAX_MAP_POINTS)
        {
            fclose(fp);
            return 0;
        }
        field_count = CsvSplitLine(line, fields, 10);
        if (field_count != header_count || xyz_col >= field_count ||
            state_col >= field_count || junction_col >= field_count ||
            (location_col >= 0 && location_col >= field_count))
        {
            fclose(fp);
            return 0;
        }
        point = &points[*count];
        if (!ParsePoint(fields[xyz_col], &point->point) ||
            !CsvParseInt(fields[state_col], &point->state) ||
            !CsvParseInt(fields[junction_col], &point->junction) ||
            (point->state != 0 && point->state != 1 && point->state != 2) ||
            (point->junction != 0 && point->junction != 1))
        {
            fclose(fp);
            return 0;
        }
        if (location_col >= 0)
        {
            if (!CsvParseInt(fields[location_col], &point->location) ||
                (point->location != 0 && point->location != 1))
            {
                fclose(fp);
                return 0;
            }
        }
        else
        {
            point->location = (point->junction == 0) ? 1 : 0;
        }
        ++*count;
    }
    if (ferror(fp) || fclose(fp) != 0)
        return 0;
    return 1;
}

// 检查目标点是否已被入/出库SKU占用或预留，避免重复分配（空车移动任务不占储位）。
static int IsReservedBySku(const SkuTable* table, const InboundPoint* point)
{
    size_t index;
    for (index = 0; index < table->count; ++index)
    {
        InboundPoint target;
        const SkuRow* row = &table->rows[index];
        if (LocalStorage_IsMoveOnlyTask(row->task_id) ||
            strcmp(row->current_segment, SKU_SEGMENT_MOVE) == 0)
            continue;
        if ((strcmp(row->status, SKU_ALLOCATED) == 0 ||
             strcmp(row->status, SKU_RUNNING) == 0 ||
             strcmp(row->status, SKU_STORED) == 0) &&
            ParsePoint(row->target_point, &target) && PointsEqual(&target, point))
            return 1;
    }
    return 0;
}

// 在同层的空闲货位里挑一个最近的：用现有规划器逐个试能不能走到，
// 再按路径距离、路径段数、坐标顺序选最优。已被其他SKU选中的货位跳过。
static int ChooseNearestStorage(const char* map_file, const SkuTable* sku_table,
                                const InboundPoint* entry, InboundPoint* selected, char* error,
                                size_t error_size)
{
    MapPoint points[LOCAL_INBOUND_MAX_MAP_POINTS];
    size_t point_count;
    size_t index;
    long long best_distance = LLONG_MAX;
    size_t best_segments = (size_t)-1;
    int found = 0;

    // Step 1：先读一次地图，下面所有候选都按这一份数据来判断。
    if (!ReadMapPoints(map_file, points, &point_count))
    {
        snprintf(error, error_size, "地图表读取失败");
        return 0;
    }
    for (index = 0; index < point_count; ++index)
    {
        RecoveryPlanResult plan;
        char planner_error[256] = {0};
        int plan_result;
        const MapPoint* candidate = &points[index];
        // Step 2：排除非空(含 PES 预约态 state=1 与有货 state=2)、转弯板、非货位(location!=1)、
        // 不同层、固定交接点、当前取货点和其他 SKU 的预占目标。
        if (candidate->state != 0 || candidate->junction != 0 ||
            candidate->point.z != entry->z ||
            !LocalStorage_CanStore(candidate->point.x, candidate->point.y,
                                   candidate->point.z, candidate->location) ||
            PointsEqual(&candidate->point, entry) ||
            IsReservedBySku(sku_table, &candidate->point))
            continue;
        memset(&plan, 0, sizeof(plan));
        // Step 3：hasrack=1按载货避障规则规划；不可达候选直接淘汰。
        // 按真实路程（毫米）、直线段数、坐标依次比较，不使用直线几何距离。
        // 3/1/1永久留空后不必强制先填第5列，仍可按本次载货路程最短选位。
        plan_result = RecoveryPlanner_PlanToTarget(
            map_file, entry->x, entry->y, entry->z, 1,
            candidate->point.x, candidate->point.y, candidate->point.z,
            &plan, planner_error, sizeof(planner_error));
        if (plan_result == RECOVERY_PLAN_OK)
        {
            size_t segments = plan.waypoint_count > 0 ? plan.waypoint_count - 1 : 0;
            if (!found || plan.total_distance < best_distance ||
                (plan.total_distance == best_distance && segments < best_segments) ||
                (plan.total_distance == best_distance && segments == best_segments &&
                 PointLess(&candidate->point, selected)))
            {
                *selected = candidate->point;
                best_distance = plan.total_distance;
                best_segments = segments;
                found = 1;
            }
        }
        // Step 4：不管这个候选能不能走到，都要释放规划结果，防止内存泄漏。
        RecoveryPlanner_FreeResult(&plan);
    }
    if (!found)
    {
        snprintf(error, error_size, "没有可达的空闲非转弯板货位");
        return 0;
    }
    return 1;
}

// 从SKU和任务表中找最大编号，生成下一个不重复的主任务号。
static unsigned int NextTaskNumber(const SkuTable* table, const char* task_file,
                                   const char* prefix)
{
    size_t index;
    unsigned int maximum = 0;
    BusinessTaskTable tasks;
    size_t prefix_length = strlen(prefix);
    if (!ReadBusinessTasks(task_file, &tasks))
        return 0;
    // 已出库的SKU行会删除，所以还要查任务表中的历史编号。
    for (index = 0; index < table->count; ++index)
    {
        unsigned int value;
        char tail;
        if (strncmp(table->rows[index].task_id, prefix, prefix_length) == 0 &&
            sscanf(table->rows[index].task_id + prefix_length, "%u%c", &value, &tail) == 1 &&
            value > maximum)
            maximum = value;
    }
    for (index = 0; index < tasks.count; ++index)
    {
        unsigned int value;
        char tail;
        if (strncmp(tasks.rows[index].parent_task_id, prefix, prefix_length) == 0 &&
            sscanf(tasks.rows[index].parent_task_id + prefix_length,
                   "%u%c", &value, &tail) == 1 && value > maximum)
            maximum = value;
    }
    if (maximum == UINT_MAX)
        return 0;
    return maximum + 1;
}

// 挑出这一轮要处理的SKU。已分配和执行中的SKU算"处理中"，表里最多只能有一条。
// 有处理中的就先恢复；否则按表中顺序选待入库或待出库的托盘。
// 返回1表示选中，0表示没有待办，-1表示同时有多条处理中记录，-2表示存在失败SKU。
static int FindActionableSku(const SkuTable* table, size_t* selected_index,
                             int* is_new)
{
    size_t index;
    int active_found = 0;
    size_t pending_index = table->count;   // 等于count表示还没找到待办记录

    // 扫描SKU表，同时记录正在执行的任务和第一条新请求。
    for (index = 0; index < table->count; ++index)
    {
        const char* status = table->rows[index].status;
        // 失败记录表示现场尚未核对，不能越过它执行后面的新任务。
        if (strcmp(status, SKU_FAILED) == 0)
            return -2;
        if (strcmp(status, SKU_ALLOCATED) == 0 || strcmp(status, SKU_RUNNING) == 0)
        {
            // 处理中的SKU超过一条，说明表被改乱了，返回-1让上层报错。
            if (active_found)
                return -1;
            *selected_index = index;
            active_found = 1;
        }
        else if (pending_index == table->count &&
                 (strcmp(status, SKU_PENDING) == 0 ||
                  (strcmp(status, SKU_STORED) == 0 &&
                   !table->rows[index].target_point[0])))
        {
            pending_index = index;
        }
    }

    // 有处理中的就先接着做它，不去碰新的。
    if (active_found)
    {
        *is_new = 0;
        return 1;
    }

    // 没有处理中的，才启动最靠前的入库或出库请求。
    if (pending_index < table->count)
    {
        *selected_index = pending_index;
        *is_new = 1;
        return 1;
    }

    // 两种都没有，说明当前空闲，返回0让常驻线程进入短暂等待。
    return 0;
}

// 给新SKU选好货位，写回SKU表并建出四个可以直接执行的子任务。
static int PrepareNewSku(const char* sku_file, const char* task_file,
                         const char* map_file, SkuTable* table,
                         size_t sku_index, char* error,
                         size_t error_size)
{
    SkuRow* sku = &table->rows[sku_index];
    SkuRow original = *sku;  // 保存分配前的托盘记录，写回前检查磁盘中的记录是否已变化。
    InboundPoint entry;
    InboundPoint target;
    int entry_state;
    int entry_junction;
    int entry_location = 0;
    char entry_pallet[64];
    unsigned int task_number;

    // Step 1：SKU起点必须是地图上可取货的非转弯点，且须为交接点或合法货位(location=1)，
    // 禁止把数据库标为非货位(location=0)的普通通道点当作入库起点。
    if (!ParsePoint(sku->start_point, &entry) ||
        !PositionDataGetPointBinding((unsigned int)entry.x, (unsigned int)entry.y,
                                     (unsigned int)entry.z, &entry_state,
                                     &entry_junction, entry_pallet,
                                     sizeof(entry_pallet)) ||
        !PositionDataGetPointLocation((unsigned int)entry.x, (unsigned int)entry.y,
                                      (unsigned int)entry.z, &entry_location) ||
        entry_junction != 0 ||
        (!LocalTaskConfig_IsHandoverPoint(entry.x, entry.y, entry.z) &&
         entry_location != 1) ||
        (entry_state != 0 && entry_state != 2))
    {
        snprintf(error, error_size, "SKU起点%s不存在或状态非法", sku->start_point);
        return 0;
    }
    if (entry_state == 2 && entry_pallet[0] &&
        strcmp(entry_pallet, sku->pallet_id) != 0)
    {
        snprintf(error, error_size, "SKU起点已绑定其他托盘: %s", entry_pallet);
        return 0;
    }

    // Step 2：从当前SKU起点出发，选择最近的可达空货位。
    if (!ChooseNearestStorage(map_file, table, &entry, &target, error, error_size))
        return 0;

    // Step 3：把人工放在SKU起点的托盘标记为有货并绑定托盘号。
    if ((entry_state == 0 || (entry_state == 2 && !entry_pallet[0])) &&
        !PositionDataUpdatePointBinding((unsigned int)entry.x, (unsigned int)entry.y,
                                        (unsigned int)entry.z, entry_state, "", 2,
                                        sku->pallet_id))
    {
        snprintf(error, error_size, "无法将SKU起点标记为有货: %s", sku->start_point);
        return 0;
    }

    // Step 4：编一个主任务号，把货位和状态先填到内存里的SKU记录上。
    task_number = NextTaskNumber(table, task_file, "IN");
    if (task_number == 0 ||
        !FormatPoint(sku->target_point, sizeof(sku->target_point), &target) ||
        snprintf(sku->task_id, sizeof(sku->task_id), "IN%06u", task_number) >=
            (int)sizeof(sku->task_id) ||
        !CopyText(sku->current_segment, sizeof(sku->current_segment), "入库点") ||
        !CopyText(sku->status, sizeof(sku->status), SKU_ALLOCATED))
    {
        snprintf(error, error_size, "生成SKU分配结果失败");
        return 0;
    }
    sku->error_code[0] = '\0';
    // Step 5：只更新当前托盘，再生成task_data.csv中的四个子任务。
    if (!ReplaceLatestSkuRow(sku_file, &original, sku, 0) ||
        !EnsureBusinessTaskRows(task_file, sku))
    {
        snprintf(error, error_size, "生成SKU或任务记录失败");
        return 0;
    }
    return 1;
}

// 出库只接受已绑定在货位的托盘；固定出口空闲且可达后才生成任务。
static int PrepareOutboundSku(const char* sku_file, const char* task_file,
                              const char* map_file, SkuTable* table,
                              size_t sku_index, char* error, size_t error_size)
{
    SkuRow* sku = &table->rows[sku_index];
    SkuRow original = *sku;  // 保存出库请求中的托盘记录，写回前检查磁盘中的记录是否已变化。
    char source_text[LOCAL_INBOUND_POINT_MAX] = {0};
    InboundPoint source;
    InboundPoint exit_point;
    int source_state, source_junction, exit_state, exit_junction;
    char source_pallet[64], exit_pallet[64], planner_error[256] = {0};
    RecoveryPlanResult plan = {0};
    unsigned int number;
    int result;

    // Step 1：清空终点只表示请求；实际取货点必须来自已完成的入库任务。
    if (strcmp(sku->status, SKU_STORED) != 0 || sku->target_point[0] ||
        !GetCompletedInboundTarget(task_file, sku, source_text, sizeof(source_text)))
    {
        snprintf(error, error_size, "出库请求缺少已完成的入库任务或终点未清空");
        return 0;
    }
    // Step 2：核对货位和托盘，并按当前层 z 读取配置的出库交接点（默认 1/1/1）。
    char outbound_point_text[LOCAL_INBOUND_POINT_MAX] = {0};
    if (!ParsePoint(source_text, &source) ||
        !LocalStorage_GetOutboundPoint(source.z, &exit_point.x, &exit_point.y))
    {
        snprintf(error, error_size, "未配置第 %d 层出库交接点或起点非法: %s",
                 source.z, source_text);
        return 0;
    }
    exit_point.z = source.z;
    snprintf(outbound_point_text, sizeof(outbound_point_text), "%d/%d/%d",
             exit_point.x, exit_point.y, exit_point.z);
    if (PointsEqual(&source, &exit_point) || source.z != exit_point.z ||
        !PositionDataGetPointBinding((unsigned int)source.x, (unsigned int)source.y,
                                     (unsigned int)source.z, &source_state,
                                     &source_junction, source_pallet, sizeof(source_pallet)) ||
        source_state != 2 || source_junction != 0 ||
        strcmp(source_pallet, sku->pallet_id) != 0)
    {
        snprintf(error, error_size, "出库货位未绑定指定托盘: %s", source_text);
        return 0;
    }
    // Step 3：出口必须是同层空闲非转弯点；先确认载货路径可达。
    if (!PositionDataGetPointBinding((unsigned int)exit_point.x, (unsigned int)exit_point.y,
                                     (unsigned int)exit_point.z, &exit_state,
                                     &exit_junction, exit_pallet, sizeof(exit_pallet)) ||
        exit_state != 0 || exit_junction != 0 || exit_pallet[0])
    {
        snprintf(error, error_size, "出库点%s未清空或不可用", outbound_point_text);
        return 0;
    }
    result = RecoveryPlanner_PlanToTarget(map_file, source.x, source.y, source.z, 1,
                                          exit_point.x, exit_point.y, exit_point.z,
                                          &plan, planner_error, sizeof(planner_error));
    RecoveryPlanner_FreeResult(&plan);
    if (result != RECOVERY_PLAN_OK)
    {
        snprintf(error, error_size, "出库点不可达: %.180s", planner_error);
        return 0;
    }
    // Step 4：保存取货点和OUT任务号，再生成四条子任务；重启后可据任务号恢复。
    number = NextTaskNumber(table, task_file, "OUT");
    if (number == 0 ||
        !CopyText(sku->start_point, sizeof(sku->start_point), source_text) ||
        !CopyText(sku->target_point, sizeof(sku->target_point), outbound_point_text) ||
        snprintf(sku->task_id, sizeof(sku->task_id), "OUT%06u", number) >=
            (int)sizeof(sku->task_id) ||
        !CopyText(sku->status, sizeof(sku->status), SKU_ALLOCATED))
    {
        snprintf(error, error_size, "生成出库分配结果失败");
        return 0;
    }
    sku->error_code[0] = '\0';
    if (!ReplaceLatestSkuRow(sku_file, &original, sku, 0) ||
        !EnsureBusinessTaskRows(task_file, sku))
    {
        snprintf(error, error_size, "生成出库SKU或任务记录失败");
        return 0;
    }
    return 1;
}

// 为无载货 A->B 空车移动请求校验点位与可达性，生成 MOV 主任务和 2 条移动子任务。
static int PrepareMoveSku(const char* sku_file, const char* task_file,
                          const char* map_file, SkuTable* table,
                          size_t sku_index, char* error, size_t error_size)
{
    SkuRow* sku = &table->rows[sku_index];
    SkuRow original = *sku;
    InboundPoint start;
    InboundPoint target;
    int start_state = 0, target_state = 0;
    RecoveryPlanResult plan = {0};
    char planner_error[256] = {0};
    unsigned int number;
    int plan_result;

    // Step 1：校验起点 A、终点 B 均在同层地图中存在（允许转弯板、通道、交接点或货位）。
    if (!ParsePoint(sku->start_point, &start) ||
        !ParsePoint(sku->target_point, &target) ||
        start.z != target.z ||
        !PositionDataGetPointState((unsigned int)start.x, (unsigned int)start.y,
                                   (unsigned int)start.z, &start_state, NULL) ||
        !PositionDataGetPointState((unsigned int)target.x, (unsigned int)target.y,
                                   (unsigned int)target.z, &target_state, NULL))
    {
        snprintf(error, error_size, "移动任务起点%s或终点%s不在同层地图中",
                 sku->start_point, sku->target_point);
        return 0;
    }

    // Step 2：按空车（hasrack=0）预检 A->B 路径可达性，提前拦截孤立/不可达点。
    plan_result = RecoveryPlanner_PlanToTarget(
        map_file, start.x, start.y, start.z, 0,
        target.x, target.y, target.z,
        &plan, planner_error, sizeof(planner_error));
    RecoveryPlanner_FreeResult(&plan);
    if (plan_result != RECOVERY_PLAN_OK)
    {
        snprintf(error, error_size, "空车路径 %s -> %s 不可达: %.180s",
                 sku->start_point, sku->target_point, planner_error);
        return 0;
    }

    // Step 3：分配唯一 MOV 主任务号，写回 SKU 表并在 task_data.csv 生成 2 条移动子任务。
    number = NextTaskNumber(table, task_file, "MOV");
    if (number == 0 ||
        snprintf(sku->task_id, sizeof(sku->task_id), "MOV%06u", number) >=
            (int)sizeof(sku->task_id) ||
        !CopyText(sku->status, sizeof(sku->status), SKU_ALLOCATED))
    {
        snprintf(error, error_size, "生成空车移动任务编号失败");
        return 0;
    }
    sku->error_code[0] = '\0';
    if (!ReplaceLatestSkuRow(sku_file, &original, sku, 0) ||
        !EnsureBusinessTaskRows(task_file, sku))
    {
        snprintf(error, error_size, "生成空车移动SKU或任务记录失败");
        return 0;
    }
    return 1;
}

// 核对取放货点后，完成入库写回或删除已出库/已完成的空车移动SKU行。
static int CompleteSku(const char* sku_file, const SkuRow* task_sku)
{
    SkuRow completed = *task_sku;  // 在副本上生成完成状态，原记录用于检查托盘信息是否已变化。
    InboundPoint entry;
    InboundPoint target;
    int pickup_state;
    int target_state;
    char pickup_pallet[64];
    char target_pallet[64];

    // 空车移动不涉及托盘和地图占用变更，完成后直接从 SKU 表移除（历史留在 task_data.csv）。
    if (LocalStorage_IsMoveOnlyTask(task_sku->task_id))
    {
        return ReplaceLatestSkuRow(sku_file, task_sku, NULL, 1);
    }

    // Step 1：确认起点已空，终点确实绑定当前托盘。
    if (!ParsePoint(task_sku->start_point, &entry) ||
        !ParsePoint(task_sku->target_point, &target) ||
        !PositionDataGetPointBinding((unsigned int)entry.x, (unsigned int)entry.y,
                                     (unsigned int)entry.z,
                                     &pickup_state, NULL, pickup_pallet,
                                     sizeof(pickup_pallet)) ||
        !PositionDataGetPointBinding((unsigned int)target.x, (unsigned int)target.y,
                                     (unsigned int)target.z, &target_state, NULL,
                                     target_pallet, sizeof(target_pallet)) ||
        pickup_state != 0 || pickup_pallet[0] || target_state != 2 ||
        strcmp(target_pallet, task_sku->pallet_id) != 0)
    {
        CopyText(completed.status, sizeof(completed.status), SKU_FAILED);
        CopyText(completed.error_code, sizeof(completed.error_code), "STATE_CONFLICT");
        ReplaceLatestSkuRow(sku_file, task_sku, &completed, 0);
        return 0;
    }
    // Step 2：出库移除库存行；入库保留该行并标记为已存储。
    if (strncmp(task_sku->task_id, "OUT", 3) == 0)
    {
        // 地图仍保留出口绑定，待实物移走后再由现场清空出口。
        return ReplaceLatestSkuRow(sku_file, task_sku, NULL, 1);
    }
    else
    {
        CopyText(completed.current_segment, sizeof(completed.current_segment), "货位");
        CopyText(completed.status, sizeof(completed.status), SKU_STORED);
    }
    completed.error_code[0] = '\0';
    return ReplaceLatestSkuRow(sku_file, task_sku, &completed, 0);
}

// 将任务表内尚未收敛的当前主任务（如规划器前置校验即失败退出时）同步标为失败，避免残留孤儿未完成行阻塞后续任务。
static void MarkBusinessTaskFailedIfPending(const char* task_file,
                                            const char* parent_task_id,
                                            const char* error_code)
{
    BusinessTaskTable table;
    size_t index;
    int updated = 0;

    if (!task_file || !*task_file || !parent_task_id || !*parent_task_id)
        return;
    if (!ReadBusinessTasks(task_file, &table))
        return;
    for (index = 0; index < table.count; ++index)
    {
        BusinessTaskRow* row = &table.rows[index];
        if (strcmp(row->parent_task_id, parent_task_id) != 0)
            continue;
        if (strcmp(row->status, TASK_COMPLETED) == 0)
            continue;
        if (strcmp(row->status, TASK_FAILED) == 0)
            return; // 已处于失败终态，无需重写
        CopyText(row->status, sizeof(row->status), TASK_FAILED);
        CopyText(row->error_code, sizeof(row->error_code),
                 (error_code && *error_code) ? error_code : "EXEC_FAILED");
        updated = 1;
        break; // 仅标记首个未完成/执行中子任务，符合规划器子任务状态前缀约束
    }
    if (updated)
        WriteBusinessTasks(task_file, &table);
}

// 将任务执行失败的结果写入SKU，并兜底同步收敛 task_data.csv 中对应主任务状态。
static int FailSku(const char* sku_file, const char* task_file,
                   const SkuRow* task_sku, const char* error_code)
{
    SkuRow failed = *task_sku;  // 在副本上生成失败状态，原记录用于检查写回前托盘信息是否已变化。
    CopyText(failed.status, sizeof(failed.status), SKU_FAILED);
    CopyText(failed.error_code, sizeof(failed.error_code), error_code);
    MarkBusinessTaskFailedIfPending(task_file, task_sku->task_id, error_code);
    return ReplaceLatestSkuRow(sku_file, task_sku, &failed, 0);
}

// 逐个处理SKU表中的待办记录，直到没有待办记录为止。每轮先等车辆就绪再读取SKU表，
// 以文件里的最新内容为准；已分配任务可根据任务号恢复，不重复建任务。
int LocalInbound_RunPendingOnce(const char* sku_file,
                                const char* task_file,
                                const char* map_file)
{
    for (;;)
    {
        SkuTable table;
        size_t sku_index = 0;
        int is_new = 0;
        int action;
        InboundPoint target;
        char task_status[LOCAL_INBOUND_TEXT_MAX] = {0};
        char error[256] = {0};
        SkuRow* sku;
        int planner_result;

        // Step 1：定位来源有效、自动、停车且无故障后，才读取最新SKU。
        if (!LocalTaskPlanner_WaitUntilReady())
            return -1;
        if (!ReadSkuTable(sku_file, &table, error, sizeof(error)))
        {
            LOG_ERROR("[local_inbound] %s", error);
            return -1;
        }
        action = FindActionableSku(&table, &sku_index, &is_new);
        if (action == -2)
        {
            LOG_ERROR("[local_inbound] 存在失败SKU，核对现场并处理该记录后才能继续");
            return -1;
        }
        if (action < 0)
        {
            LOG_ERROR("[local_inbound] 同时存在多个已分配或执行中的SKU");
            return -1;
        }
        if (action == 0)   // 没有需要执行的任务
            return 0;
        sku = &table.rows[sku_index];   // action == 1

        // Step 2：新请求生成任务；已分配或执行中的请求恢复原任务。
        if (is_new)
        {
            int prepared;
            if (strcmp(sku->status, SKU_PENDING) == 0 &&
                strcmp(sku->current_segment, SKU_SEGMENT_MOVE) == 0)
                prepared = PrepareMoveSku(sku_file, task_file, map_file, &table,
                                          sku_index, error, sizeof(error));
            else if (strcmp(sku->status, SKU_PENDING) == 0)
                prepared = PrepareNewSku(sku_file, task_file, map_file, &table,
                                         sku_index, error, sizeof(error));
            else if (strcmp(sku->status, SKU_STORED) == 0 &&
                     !sku->target_point[0])
                prepared = PrepareOutboundSku(sku_file, task_file, map_file, &table,
                                              sku_index, error, sizeof(error));
            else
            {
                snprintf(error, sizeof(error), "未分配SKU的位置段无效: %s",
                         sku->current_segment);
                prepared = 0;
            }
            if (!prepared)
            {
                LOG_ERROR("[local_inbound] 托盘%s分配失败: %s", sku->pallet_id, error);
                return -1;
            }
            sku = &table.rows[sku_index];
            LOG_WARN("[local_inbound] 已生成任务: pallet=%s task=%s target=%s",
                     sku->pallet_id, sku->task_id, sku->target_point);
        }
        else
        {
            if (!ParsePoint(sku->target_point, &target) ||
                !EnsureBusinessTaskRows(task_file, sku))
            {
                LOG_ERROR("[local_inbound] 无法恢复托盘%s的任务", sku->pallet_id);
                return -1;
            }
        }

        // Step 3：已完成则收尾并处理下一条；已失败则结束本轮处理，常驻线程仍会继续检查。
        if (!GetBusinessTaskStatus(task_file, sku->task_id,
                                   task_status, sizeof(task_status)))
            return -1;
        if (strcmp(task_status, TASK_COMPLETED) == 0)
        {
            if (!CompleteSku(sku_file, sku))
                return -1;
            continue;
        }
        if (strcmp(task_status, TASK_FAILED) == 0)
        {
            FailSku(sku_file, task_file, sku, "EXEC_FAILED");
            return -1;
        }

        // Step 4：真实执行模式下，先把SKU标成执行中再让车辆动作。
        if (Task_IsLocalExecutionEnabled())
        {
            SkuRow allocated = *sku;  // 保存状态修改前的托盘记录，写回前检查该记录是否已变化。
            CopyText(sku->status, sizeof(sku->status), SKU_RUNNING);
            sku->error_code[0] = '\0';
            if (!ReplaceLatestSkuRow(sku_file, &allocated, sku, 0))
                return -1;
        }

        // Step 5：执行任务，再查一次状态：完成就处理下一条，只规划则保留，其余算失败。
        planner_result = LocalTaskPlanner_RunTaskOnce(task_file, map_file, sku->task_id);
        if (!GetBusinessTaskStatus(task_file, sku->task_id,
                                   task_status, sizeof(task_status)))
            return -1;
        if (strcmp(task_status, TASK_COMPLETED) == 0)
        {
            if (!CompleteSku(sku_file, sku))
                return -1;
            continue;
        }
        if (strcmp(task_status, TASK_PENDING) == 0 &&
            !Task_IsLocalExecutionEnabled() && planner_result == 0)
        {
            LOG_WARN("[local_inbound] 仅规划完成，SKU保持已分配: pallet=%s task=%s",
                     sku->pallet_id, sku->task_id);
            return 0;
        }
        FailSku(sku_file, task_file, sku,
                planner_result == 0 ? "TASK_NOT_COMPLETED" : "EXEC_FAILED");
        return -1;
    }
}

// 快速检测 sku_file 是否存在且包含待处理或异常记录；无文件/空表静默返回 0。
int LocalInbound_HasPendingWork(const char* sku_file)
{
    SkuTable table;
    char error[256] = {0};
    FILE* fp;
    size_t sku_index = 0;
    int is_new = 0;
    int action;

    if (!sku_file || !*sku_file)
        return 0;
    fp = fopen(sku_file, "r");
    if (!fp)
        return 0;
    fclose(fp);

    if (!ReadSkuTable(sku_file, &table, error, sizeof(error)))
        return 1; // 文件存在但格式损坏时交由主流程记录错误日志
    action = FindActionableSku(&table, &sku_index, &is_new);
    return action != 0;
}
