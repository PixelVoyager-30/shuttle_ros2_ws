#include "../../src/shuttle_core/src/app/recovery_planner.h"

#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <string>

static int g_failures = 0;
static int g_file_index = 0;

/*
* 本质上 recovery_planner_test.cpp就是对 RecoveryPlanner_Plan()进行独立单元测试。
*/

#define CHECK_TRUE(condition, message)                                      \
    do {                                                                    \
        if (!(condition)) {                                                 \
            std::cerr << "FAIL: " << message << std::endl;                 \
            ++g_failures;                                                   \
        }                                                                   \
    } while (0)

static std::string WriteFixture(const std::string& body)
{
    std::string path = "build/recovery_planner_test_" +
                       std::to_string(++g_file_index) + ".csv";
    std::ofstream output(path.c_str());
    output << "xyz,distance_x,distance_y,state,junction,RSSI\n";
    output << body;
    output.close();
    return path;
}

static void FreeAndRemove(const std::string& path, RecoveryPlanResult* result)
{
    RecoveryPlanner_FreeResult(result);
    // std::remove(path.c_str());
}

static void PrintPlan(const char* test_name,
                      int code,
                      const RecoveryPlanResult& result,
                      const char* error)
{
    std::cout << "\n[" << test_name << "] code=" << code;

    if (code != RECOVERY_PLAN_OK)
    {
        std::cout << ", error=" << (error ? error : "") << std::endl;
        return;
    }

    std::cout << ", target_rssi=" << result.target_rssi
              << ", distance=" << result.total_distance << "mm"
              << std::endl;

    std::cout << "完整路径: ";
    for (size_t i = 0; i < result.count; ++i)
    {
        if (i > 0)
            std::cout << " -> ";

        std::cout << result.points[i].x << "/"
                  << result.points[i].y << "/"
                  << result.points[i].z;
    }
    std::cout << std::endl;

    std::cout << "执行路径: ";
    for (size_t i = 0; i < result.waypoint_count; ++i)
    {
        if (i > 0)
            std::cout << " -> ";

        std::cout << result.waypoints[i].x << "/"
                  << result.waypoints[i].y << "/"
                  << result.waypoints[i].z;
    }
    std::cout << std::endl;
}

// test1:
static void TestJunctionRouteAndEmptyRssiTransit(void)
{
    std::string path = WriteFixture(
        "1/1/1,0,0,0,0,-70\n"
        "1/2/1,0,100,0,0,\n"
        "1/3/1,0,200,0,0,-40\n"
        "2/1/1,100,0,0,1,-60\n"
        "2/2/1,100,100,0,1,\n"
        "2/3/1,100,200,0,1,-50\n");
    RecoveryPlanResult result = {0};
    char error[256] = {0};
    int code = RecoveryPlanner_Plan(path.c_str(), 1, 1, 1, 0,
                                    &result, error, sizeof(error));
    PrintPlan(__func__, code, result, error);
    
    CHECK_TRUE(code == RECOVERY_PLAN_OK, error);
    CHECK_TRUE(result.target_rssi == -40, "应选择RSSI=-40的1/3/1");
    CHECK_TRUE(result.count == 5, "应通过x=2转弯板到达1/3/1");
    CHECK_TRUE(result.points && result.points[2].x == 2 && result.points[2].y == 2,
               "空RSSI的2/2/1应可作为途经点");
    CHECK_TRUE(result.waypoint_count == 4,
               "一次连续纵向移动应压缩为一个直线段");
    FreeAndRemove(path, &result);
}

// test2:测试当前载货情况下如何去最强且无货物的点位
static void TestLoadedObstacleAndFallback(void)
{
    std::string path = WriteFixture(
        "1/1/1,0,0,0,0,-70\n"
        "1/2/1,0,100,0,0,\n"
        "1/3/1,0,200,2,0,-30\n"
        "2/1/1,100,0,0,1,-60\n"
        "2/2/1,100,100,0,1,-55\n"
        "2/3/1,100,200,0,1,-50\n"
        "5/3/1,500,200,0,0,-20\n");
    RecoveryPlanResult result = {0};
    char error[256] = {0};
    int code = RecoveryPlanner_Plan(path.c_str(), 1, 1, 1, 1,
                                    &result, error, sizeof(error));
    PrintPlan(__func__, code, result, error);
    CHECK_TRUE(code == RECOVERY_PLAN_OK, error);
    CHECK_TRUE(result.target_rssi == -50, "不可达-20和障碍-30后应降级到-50");
    CHECK_TRUE(result.points && result.points[result.count - 1].x == 2 &&
               result.points[result.count - 1].y == 3,
               "载货目标应为2/3/1");
    FreeAndRemove(path, &result);
}

// test3:测试相同RSSI时选择最近的点
static void TestEqualRssiChoosesNearest(void)
{
    std::string path = WriteFixture(
        "1/1/1,0,0,0,0,-70\n"
        "2/1/1,100,0,0,1,-40\n"
        "2/2/1,100,100,0,1,-40\n");
    RecoveryPlanResult result = {0};
    char error[256] = {0};
    int code = RecoveryPlanner_Plan(path.c_str(), 1, 1, 1, 0,
                                    &result, error, sizeof(error));
    PrintPlan(__func__, code, result, error);
    CHECK_TRUE(code == RECOVERY_PLAN_OK, error);
    CHECK_TRUE(result.count == 2, "同RSSI应选择更近的2/1/1");
    CHECK_TRUE(result.points && result.points[1].x == 2 && result.points[1].y == 1,
               "最近目标坐标错误");
    FreeAndRemove(path, &result);
}

// test4:
static void TestOccupiedStartMayLeave(void)
{
    std::string path = WriteFixture(
        "1/1/1,0,0,2,0,-20\n"
        "2/1/1,100,0,0,1,-40\n");
    RecoveryPlanResult result = {0};
    char error[256] = {0};
    int code = RecoveryPlanner_Plan(path.c_str(), 1, 1, 1, 1,
                                    &result, error, sizeof(error));
    PrintPlan(__func__, code, result, error);
    CHECK_TRUE(code == RECOVERY_PLAN_OK, error);
    CHECK_TRUE(result.count == 2, "载货时state=2起点应允许离开");
    CHECK_TRUE(result.target_rssi == -40, "state=2起点不能重新作为目标");
    FreeAndRemove(path, &result);
}

// test5
static void TestInvalidCsv(void)
{
    std::string path = WriteFixture(
        "1/1/1,0,0,0,2,-50\n");
    RecoveryPlanResult result = {0};
    char error[256] = {0};
    int code = RecoveryPlanner_Plan(path.c_str(), 1, 1, 1, 0,
                                    &result, error, sizeof(error));
    PrintPlan(__func__, code, result, error);
    CHECK_TRUE(code == RECOVERY_PLAN_INVALID_CSV, "junction=2应被拒绝");
    FreeAndRemove(path, &result);
}

// test6:
static void TestNonJunctionCannotMoveAlongY(void)
{
    std::string path = WriteFixture(
        "1/1/1,0,0,0,0,\n"
        "1/2/1,0,100,0,0,-20\n");
    RecoveryPlanResult result = {0};
    char error[256] = {0};
    int code = RecoveryPlanner_Plan(path.c_str(), 1, 1, 1, 0,
                                    &result, error, sizeof(error));
    PrintPlan(__func__, code, result, error);
    CHECK_TRUE(code == RECOVERY_PLAN_NO_TARGET,
               "非junction行不能直接沿y到达相邻点");
    FreeAndRemove(path, &result);
}

// test7:当前位置不能作为恢复目标
static void TestCurrentPointExcludedFromTarget(void)
{
    std::string path = WriteFixture(
        "1/1/1,0,0,0,0,-20\n"
        "2/1/1,100,0,0,1,-40\n");
    RecoveryPlanResult result = {0};
    char error[256] = {0};
    int code = RecoveryPlanner_Plan(path.c_str(), 1, 1, 1, 0,
                                    &result, error, sizeof(error));
    PrintPlan(__func__, code, result, error);
    CHECK_TRUE(code == RECOVERY_PLAN_OK, error);
    CHECK_TRUE(result.count == 2 && result.total_distance == 100,
               "当前点即使RSSI最强也不能作为恢复目标");
    CHECK_TRUE(result.target_rssi == -40 && result.points &&
               result.points[result.count - 1].x == 2,
               "应选择当前位置以外的可达RSSI目标");
    FreeAndRemove(path, &result);
}

// test8:
static void TestOnlyCurrentPointHasRssi(void)
{
    std::string path = WriteFixture(
        "1/1/1,0,0,0,0,-20\n"
        "2/1/1,100,0,0,1,\n");
    RecoveryPlanResult result = {0};
    char error[256] = {0};
    int code = RecoveryPlanner_Plan(path.c_str(), 1, 1, 1, 0,
                                    &result, error, sizeof(error));
    PrintPlan(__func__, code, result, error);
    CHECK_TRUE(code == RECOVERY_PLAN_NO_TARGET,
               "只有当前位置有RSSI时应报告没有恢复目标");
    FreeAndRemove(path, &result);
}

// test9:重复点位
static void TestDuplicateAndOutOfRangeCsv(void)
{
    std::string duplicate_path = WriteFixture(
        "1/1/1,0,0,0,0,-50\n"
        "1/1/1,0,0,0,0,-40\n");
    RecoveryPlanResult result = {0};
    char error[256] = {0};
    int code = RecoveryPlanner_Plan(duplicate_path.c_str(), 1, 1, 1, 0,
                                    &result, error, sizeof(error));
    PrintPlan(__func__, code, result, error);
    CHECK_TRUE(code == RECOVERY_PLAN_INVALID_CSV, "重复xyz应被拒绝");
    FreeAndRemove(duplicate_path, &result);

    // unsigned char start_point[3];  unsigned char 的范围是 0~255，超过255 会报错
    std::string range_path = WriteFixture(
        "256/1/1,0,0,0,0,-50\n");
    code = RecoveryPlanner_Plan(range_path.c_str(), 1, 1, 1, 0,
                                &result, error, sizeof(error));
    PrintPlan(__func__, code, result, error);
    CHECK_TRUE(code == RECOVERY_PLAN_INVALID_CSV, "超过协议字节范围的坐标应被拒绝");
    FreeAndRemove(range_path, &result);
}

// test10:
static void TestStraightPathCompression(void)
{
    std::string path = WriteFixture(
        "1/1/1,0,0,0,0,-70\n"
        "2/1/1,100,0,0,1,\n"
        "3/1/1,200,0,0,0,\n"
        "4/1/1,300,0,0,1,-20\n");
    RecoveryPlanResult result = {0};
    char error[256] = {0};
    int code = RecoveryPlanner_Plan(path.c_str(), 1, 1, 1, 0,
                                    &result, error, sizeof(error));

    PrintPlan(__func__, code, result, error);
    CHECK_TRUE(code == RECOVERY_PLAN_OK, error);
    CHECK_TRUE(result.count == 4, "完整路径应保留四个相邻点");
    CHECK_TRUE(result.waypoint_count == 2,
               "同方向连续点应压缩为起点和终点");
    CHECK_TRUE(result.waypoints && result.waypoints[0].x == 1 &&
               result.waypoints[1].x == 4,
               "直线路径压缩后的端点不正确");
    FreeAndRemove(path, &result);
}

// test11:
static void TestEqualDistancePathUsesFewerSegments(void)
{
    std::string path = WriteFixture(
        "2/1/1,100,0,0,1,-70\n"
        "3/1/1,200,0,0,0,\n"
        "4/1/1,300,0,0,1,\n"
        "2/2/1,100,100,0,1,\n"
        "3/2/1,200,100,0,0,\n"
        "4/2/1,300,100,0,1,\n"
        "2/3/1,100,200,0,1,\n"
        "3/3/1,200,200,0,0,\n"
        "4/3/1,300,200,0,1,-20\n");
    RecoveryPlanResult result = {0};
    char error[256] = {0};
    int code = RecoveryPlanner_Plan(path.c_str(), 2, 1, 1, 0,
                                    &result, error, sizeof(error));
    PrintPlan(__func__, code, result, error);
    CHECK_TRUE(code == RECOVERY_PLAN_OK, error);
    CHECK_TRUE(result.total_distance == 400, "等距网格的最短距离应为400mm");
    CHECK_TRUE(result.count == 5, "完整最短路径应包含五个相邻点");
    CHECK_TRUE(result.waypoint_count == 3,
               "等距离路径应选择只有一次转弯的两段路线");
    FreeAndRemove(path, &result);
}

// test12：同RSSI同距离时应选择直线段更少的目标
static void TestEqualRssiTargetUsesFewerSegments(void)
{
    std::string path = WriteFixture(
        "1/1/1,0,0,0,0,-70\n"
        "2/1/1,100,0,0,1,\n"
        "3/1/1,200,0,0,0,-40\n"
        "1/2/1,0,100,0,0,\n"
        "2/2/1,100,100,0,1,-40\n");
    RecoveryPlanResult result = {0};
    char error[256] = {0};
    int code = RecoveryPlanner_Plan(path.c_str(), 1, 1, 1, 0,
                                    &result, error, sizeof(error));
    PrintPlan(__func__, code, result, error);
    CHECK_TRUE(code == RECOVERY_PLAN_OK, error);
    CHECK_TRUE(result.total_distance == 200, "两个同RSSI目标距离应相同");
    CHECK_TRUE(result.points && result.points[result.count - 1].x == 3 &&
               result.points[result.count - 1].y == 1,
               "同RSSI同距离时应选择直线段更少的目标");
    CHECK_TRUE(result.waypoint_count == 2,
               "被选目标应能通过单一直线段到达");
    FreeAndRemove(path, &result);
}

// test13：
static void TestLoadedObstacleKeepsDetourTurns(void)
{
    std::string path = WriteFixture(
        "2/1/1,100,0,0,1,-70\n"
        "3/1/1,200,0,0,0,\n"
        "4/1/1,300,0,0,1,\n"
        "2/2/1,100,100,2,1,\n"
        "3/2/1,200,100,0,0,\n"
        "4/2/1,300,100,0,1,\n"
        "2/3/1,100,200,0,1,-20\n"
        "3/3/1,200,200,0,0,\n"
        "4/3/1,300,200,0,1,\n");
    RecoveryPlanResult result = {0};
    char error[256] = {0};
    int code = RecoveryPlanner_Plan(path.c_str(), 2, 1, 1, 1,
                                    &result, error, sizeof(error));
    PrintPlan(__func__, code, result, error);
    CHECK_TRUE(code == RECOVERY_PLAN_OK, error);
    CHECK_TRUE(result.count == 7, "载货时完整路径应绕过state=2点");
    CHECK_TRUE(result.waypoint_count == 4,
               "压缩路径必须保留绕障碍所需的两个转角");
    CHECK_TRUE(result.waypoints &&
               result.waypoints[1].x == 4 && result.waypoints[1].y == 1 &&
               result.waypoints[2].x == 4 && result.waypoints[2].y == 3,
               "绕障碍的执行关键点不正确");
    FreeAndRemove(path, &result);
}

// test14:
static void TestMissingPointCannotBeCompressedAcross(void)
{
    std::string path = WriteFixture(
        "1/1/1,0,0,0,0,-70\n"
        "3/1/1,200,0,0,0,-20\n");
    RecoveryPlanResult result = {0};
    char error[256] = {0};
    int code = RecoveryPlanner_Plan(path.c_str(), 1, 1, 1, 0,
                                    &result, error, sizeof(error));
    PrintPlan(__func__, code, result, error);
    CHECK_TRUE(code == RECOVERY_PLAN_NO_TARGET,
               "缺失相邻点时不能把两侧点位压缩成直达线段");
    FreeAndRemove(path, &result);
}

// test15:
static void TestTargetCoordinateTieBreak(void)
{
    std::string path = WriteFixture(
        "1/2/1,0,100,0,0,-40\n"
        "2/2/1,100,100,0,1,\n"
        "3/2/1,200,100,0,0,-40\n");
    RecoveryPlanResult result = {0};
    char error[256] = {0};
    int code = RecoveryPlanner_Plan(path.c_str(), 2, 2, 1, 0,
                                    &result, error, sizeof(error));
    PrintPlan(__func__, code, result, error);
    CHECK_TRUE(code == RECOVERY_PLAN_OK, error);
    CHECK_TRUE(result.points && result.points[result.count - 1].x == 1,
               "RSSI、距离和直线段数相同时应选择坐标顺序更小的目标");
    FreeAndRemove(path, &result);
}

static void TestPlanToExplicitTargetWithoutRssi(void)
{
    std::string path = WriteFixture(
        "1/1/1,0,0,0,0,-70\n"
        "2/1/1,100,0,0,1,\n"
        "2/2/1,100,100,0,1,\n"
        "3/2/1,200,100,0,0,\n");
    RecoveryPlanResult result = {0};
    char error[256] = {0};
    int code = RecoveryPlanner_PlanToTarget(
        path.c_str(), 1, 1, 1, 0, 3, 2, 1,
        &result, error, sizeof(error));

    PrintPlan(__func__, code, result, error);
    CHECK_TRUE(code == RECOVERY_PLAN_OK, error);
    CHECK_TRUE(result.target_rssi == -999,
               "指定目标没有RSSI时仍应允许规划并标记RSSI无效");
    CHECK_TRUE(result.count == 4 && result.waypoint_count == 4,
               "指定目标路径应保留完整路径并压缩转弯点");
    CHECK_TRUE(result.points && result.points[result.count - 1].x == 3 &&
               result.points[result.count - 1].y == 2,
               "定点规划终点必须严格等于调用方目标");
    FreeAndRemove(path, &result);
}

static void TestPlanToTargetRejectsLoadedBlockedPoint(void)
{
    std::string path = WriteFixture(
        "1/1/1,0,0,0,0,-70\n"
        "2/1/1,100,0,2,1,\n");
    RecoveryPlanResult result = {0};
    char error[256] = {0};
    int code = RecoveryPlanner_PlanToTarget(
        path.c_str(), 1, 1, 1, 1, 2, 1, 1,
        &result, error, sizeof(error));

    PrintPlan(__func__, code, result, error);
    CHECK_TRUE(code == RECOVERY_PLAN_TARGET_BLOCKED,
               "载货时state=2指定目标应被明确拒绝");
    FreeAndRemove(path, &result);
}

static void TestPlanToTargetMissingAndCrossLayer(void)
{
    std::string path = WriteFixture(
        "1/1/1,0,0,0,0,-70\n"
        "2/1/1,100,0,0,1,\n");
    RecoveryPlanResult result = {0};
    char error[256] = {0};
    int code = RecoveryPlanner_PlanToTarget(
        path.c_str(), 1, 1, 1, 0, 3, 1, 1,
        &result, error, sizeof(error));
    CHECK_TRUE(code == RECOVERY_PLAN_TARGET_NOT_FOUND,
               "CSV中不存在的指定目标应返回TARGET_NOT_FOUND");
    RecoveryPlanner_FreeResult(&result);

    code = RecoveryPlanner_PlanToTarget(
        path.c_str(), 1, 1, 1, 0, 2, 1, 2,
        &result, error, sizeof(error));
    CHECK_TRUE(code == RECOVERY_PLAN_INVALID_ARGUMENT,
               "第一阶段应拒绝跨层指定目标");
    FreeAndRemove(path, &result);
}

static void TestPlanToSamePointReturnsZeroDistance(void)
{
    std::string path = WriteFixture("1/1/1,0,0,0,0,\n");
    RecoveryPlanResult result = {0};
    char error[256] = {0};
    int code = RecoveryPlanner_PlanToTarget(
        path.c_str(), 1, 1, 1, 0, 1, 1, 1,
        &result, error, sizeof(error));

    PrintPlan(__func__, code, result, error);
    CHECK_TRUE(code == RECOVERY_PLAN_OK, error);
    CHECK_TRUE(result.count == 1 && result.waypoint_count == 1 &&
               result.total_distance == 0,
               "起终点相同时应返回一个点的零距离路径");
    FreeAndRemove(path, &result);
}

int main(void)
{
    TestJunctionRouteAndEmptyRssiTransit();
    TestLoadedObstacleAndFallback();
    TestEqualRssiChoosesNearest();
    TestOccupiedStartMayLeave();
    TestInvalidCsv();
    TestNonJunctionCannotMoveAlongY();
    TestCurrentPointExcludedFromTarget();
    TestOnlyCurrentPointHasRssi();
    TestDuplicateAndOutOfRangeCsv();
    TestStraightPathCompression();
    TestEqualDistancePathUsesFewerSegments();
    TestEqualRssiTargetUsesFewerSegments();
    TestLoadedObstacleKeepsDetourTurns();
    TestMissingPointCannotBeCompressedAcross();
    TestTargetCoordinateTieBreak();
    TestPlanToExplicitTargetWithoutRssi();
    TestPlanToTargetRejectsLoadedBlockedPoint();
    TestPlanToTargetMissingAndCrossLayer();
    TestPlanToSamePointReturnsZeroDistance();

    if (g_failures != 0)
    {
        std::cerr << g_failures << " planner test(s) failed" << std::endl;
        return 1;
    }
    std::cout << "All recovery planner tests passed" << std::endl;
    return 0;
}
