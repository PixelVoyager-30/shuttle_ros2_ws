/* 真实选位和路径算法；车辆、地图提交用隔离夹具模拟，不接触现场CSV或CAN。 */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#ifdef _WIN32
#include <io.h>
#define LOCAL_INBOUND_FSYNC(fd) _commit(fd)
static int HostRename(const char* from, const char* to)
{
    remove(to);
    return rename(from, to);
}
#define LOCAL_INBOUND_RENAME(from, to) HostRename((from), (to))
#endif
#include "../../src/shuttle_core/src/app/local_inbound.c"

typedef struct { int state; char pallet[64]; } Cell;
static Cell cells[6][14];
static const char* map_path = "build/test/storage_full_map.csv";
static const char* sku_path = "build/test/storage_full_sku.csv";
static const char* task_path = "build/test/storage_full_tasks.csv";
static InboundPoint vehicle = {1,1,1};
static long long inbound_distance;
static int executed;

static void WriteText(const char* path, const char* text)
{
    FILE* fp = fopen(path, "w");
    assert(fp && fputs(text, fp) >= 0);
    assert(fclose(fp) == 0);
}

static int CellLocation(int x, int y)
{
    /* 与数据库一致：转弯板(x=2,4)及通道禁放点 3/1/1 的 location=0，其余货位为 1。 */
    if (x == 2 || x == 4) return 0;
    if (x == 3 && y == 1) return 0;
    return 1;
}

static void SaveMap(void)
{
    FILE* fp = fopen(map_path, "w");
    assert(fp);
    fputs("xyz,distance_x,distance_y,state,junction,RSSI,pallet_id,location\n", fp);
    for (int x = 1; x <= 5; ++x)
        for (int y = 1; y <= 13; ++y)
            fprintf(fp, "%d/%d/1,%d,%d,%d,%d,-50,%s,%d\n", x, y,
                    (x-1)*1040, (y-1)*1440, cells[x][y].state,
                    x == 2 || x == 4, cells[x][y].pallet, CellLocation(x, y));
    assert(fclose(fp) == 0);
}

int Task_IsLocalExecutionEnabled(void) { return 1; }
int LocalTaskPlanner_WaitUntilReady(void) { return 1; }
int PositionDataGetPointLocation(unsigned int x, unsigned int y, unsigned int z,
                                 int* out_location)
{
    if (!out_location || x < 1 || x > 5 || y < 1 || y > 13 || z != 1) return 0;
    *out_location = CellLocation((int)x, (int)y);
    return 1;
}
int PositionDataGetPointBinding(unsigned int x, unsigned int y, unsigned int z,
                               int* state, int* junction, char* pallet, size_t size)
{
    if (x < 1 || x > 5 || y < 1 || y > 13 || z != 1) return 0;
    if (state) *state = cells[x][y].state;
    if (junction) *junction = x == 2 || x == 4;
    snprintf(pallet, size, "%s", cells[x][y].pallet);
    return 1;
}

int PositionDataUpdatePointBinding(unsigned int x, unsigned int y, unsigned int z,
                                  int expected, const char* old_pallet,
                                  int state, const char* pallet)
{
    if (x < 1 || x > 5 || y < 1 || y > 13 || z != 1 ||
        cells[x][y].state != expected || strcmp(cells[x][y].pallet, old_pallet))
        return 0;
    cells[x][y].state = state;
    snprintf(cells[x][y].pallet, sizeof(cells[x][y].pallet), "%s", pallet);
    SaveMap();
    return 1;
}

/* 两种路径表示都检查；尤其不能只检查压缩段终点。 */
static long long CheckRoute(InboundPoint a, InboundPoint b, int loaded)
{
    RecoveryPlanResult plan = {0};
    char error[256];
    assert(RecoveryPlanner_PlanToTarget(map_path, a.x,a.y,a.z,loaded,b.x,b.y,b.z,
                                        &plan,error,sizeof(error)) == RECOVERY_PLAN_OK);
    for (size_t i = 1; i < plan.count; ++i)
    {
        RecoveryPathPoint p = plan.points[i], prev = plan.points[i-1];
        assert(p.z == 1 && abs(p.x-prev.x)+abs(p.y-prev.y) == 1);
        if (loaded) assert(cells[p.x][p.y].state == 0 && !cells[p.x][p.y].pallet[0]);
    }
    for (size_t i = 1; i < plan.waypoint_count; ++i)
    {
        RecoveryPathPoint p = plan.waypoints[i-1], end = plan.waypoints[i];
        assert((p.x == end.x) != (p.y == end.y));
        int dx = (end.x > p.x)-(end.x < p.x);
        int dy = (end.y > p.y)-(end.y < p.y);
        do {
            p.x += dx; p.y += dy;
            if (loaded) assert(cells[p.x][p.y].state == 0 && !cells[p.x][p.y].pallet[0]);
        } while (p.x != end.x || p.y != end.y);
    }
    long long distance = plan.total_distance;
    RecoveryPlanner_FreeResult(&plan);
    return distance;
}

int LocalTaskPlanner_RunTaskOnce(const char* file, const char* map, const char* parent)
{
    static BusinessTaskTable table;
    (void)map;
    assert(ReadBusinessTasks(file, &table));
    ++executed;
    for (size_t i = 0; i < table.count; ++i)
    {
        BusinessTaskRow* row = &table.rows[i];
        if (strcmp(row->parent_task_id, parent)) continue;
        if (row->sequence_no == 3)
        {
            InboundPoint a, b;
            assert(ParsePoint(row->start_point, &a) && ParsePoint(row->target_point, &b));
            CheckRoute(vehicle, a, 0);
            long long distance = CheckRoute(a, b, 1);
            if (strncmp(parent, "IN", 2) == 0)
            {
                /* 独立的几何距离下界：两侧通道始终留空时，该下界必须能达到。 */
                long long best = LLONG_MAX;
                for (int x = 1; x <= 5; x += 2)
                    for (int y = 1; y <= 13; ++y)
                        if (!(y == 1 && (x == 1 || x == 3)) && !cells[x][y].state)
                        {
                            long long d = (y-1)*1440 + (x == 1 ? 2080 : (x-1)*1040);
                            if (d < best) best = d;
                        }
                assert(distance == best);
                inbound_distance += distance;
                printf("IN %02d -> %d/%d/%d (%lld mm)\n", executed,b.x,b.y,b.z,distance);
            }
            assert(LocalStorage_CanDrop(parent,b.x,b.y,b.z,CellLocation(b.x,b.y)));
            assert(PositionDataUpdatePointBinding(a.x,a.y,a.z,2,row->pallet_id,0,""));
            assert(PositionDataUpdatePointBinding(b.x,b.y,b.z,0,"",2,row->pallet_id));
            vehicle = b;
        }
        strcpy(row->status, TASK_COMPLETED);
    }
    assert(WriteBusinessTasks(file, &table));
    return 0;
}

static void LoadSku(SkuTable* table)
{
    char error[256];
    assert(ReadSkuTable(sku_path,table,error,sizeof(error)));
}

static void TestFillAndDrain(void)
{
    static SkuTable table;
    static BusinessTaskTable tasks;
    WriteText(sku_path, SKU_HEADER "\n");
    WriteText(task_path, BUSINESS_TASK_HEADER "\n");
    SaveMap();
    for (int i = 1; i <= 37; ++i)
    {
        FILE* fp = fopen(sku_path,"a");
        assert(fp);
        fprintf(fp,"P%03d,托盘,1/1/1,入库点,0,,,\n",i);
        assert(fclose(fp) == 0);
        assert(LocalInbound_RunPendingOnce(sku_path,task_path,map_path) == 0);
        LoadSku(&table);
        assert(table.count == (size_t)i);
        assert(!strcmp(table.rows[i-1].status,SKU_STORED));
        assert(!cells[1][1].state && !cells[3][1].state);
    }
    assert(inbound_distance == 440960);
    LoadSku(&table);
    InboundPoint entry = {1,1,1}, target;
    char error[256];
    assert(!ChooseNearestStorage(map_path,&table,&entry,&target,error,sizeof(error)));
    int occupied[6] = {0};
    for (int x = 1; x <= 5; ++x)
        for (int y = 1; y <= 13; ++y)
            if (cells[x][y].state == 2)
            {
                ++occupied[x];
                /* 满库不移开任何其他托盘：逐个核验空车到达和载货直接出库。 */
                CheckRoute(entry,(InboundPoint){x,y,1},0);
                CheckRoute((InboundPoint){x,y,1},entry,1);
            }
    assert(occupied[1] == 12 && occupied[3] == 12 && occupied[5] == 13);
    assert(occupied[2] == 0 && occupied[4] == 0);
    /* 先出第5列，再任意顺序清空其余；每次交接后人工移走出口托盘。 */
    for (int i = 0; i < 37; ++i)
    {
        LoadSku(&table);
        size_t chosen = table.count-1;
        for (size_t j = 0; j < table.count; ++j)
            if (table.rows[j].target_point[0] == '5') { chosen = j; break; }
        SkuRow row = table.rows[chosen];
        table.rows[chosen].target_point[0] = '\0';
        assert(WriteSkuTable(sku_path,&table));
        assert(LocalInbound_RunPendingOnce(sku_path,task_path,map_path) == 0);
        assert(!strcmp(cells[1][1].pallet,row.pallet_id));
        assert(PositionDataUpdatePointBinding(1,1,1,2,row.pallet_id,0,""));
        assert(!cells[3][1].state);
    }
    LoadSku(&table);
    assert(table.count == 0 && executed == 74);
    assert(ReadBusinessTasks(task_path,&tasks) && tasks.count == 296);
    puts("37 slots full (12/12/13); all 37 directly outbound reachable; 74 tasks completed");
}

static void TestReservedRequests(void)
{
    SkuRow sku = {0};
    strcpy(sku.task_id,"IN_BAD");
    strcpy(sku.target_point,"3/1/1");
    assert(!EnsureBusinessTaskRows(task_path,&sku));
    strcpy(sku.target_point,"1/1/1");
    assert(!EnsureBusinessTaskRows(task_path,&sku));
    WriteText(sku_path,SKU_HEADER "\nBAD,托盘,3/1/1,入库点,0,,,\n");
    assert(LocalInbound_RunPendingOnce(sku_path,task_path,map_path) == -1);
    assert(!cells[3][1].state && executed == 74);
}

int main(void)
{
    TestFillAndDrain();
    TestReservedRequests();
    puts("local_storage_integration_test: PASS");
    return 0;
}
