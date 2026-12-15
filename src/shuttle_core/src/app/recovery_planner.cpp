/**
 * @file recovery_planner.cpp
 * @brief 根据点位地图计算同层行驶路径
 *
 * 读取地图、判断点位可通行，并将路径压缩为车辆可执行的直线段。
 * 不负责选择业务货位或下发车辆动作。
 */

#include "recovery_planner.h"

#include <algorithm>
#include <cerrno>
#include <climits>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <limits>
#include <new>
#include <queue>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

#include "../common/log.h"

namespace
{
const long long kInfinity = std::numeric_limits<long long>::max() / 4;
const int kSegmentInfinity = INT_MAX / 4;
const int kRssiUnavailable = -999;

// 方向同时区分坐标轴和正反方向，避免把掉头误认为同一条直线段。
enum MoveDirection
{
    DIRECTION_NONE = 0,
    DIRECTION_X_NEGATIVE,
    DIRECTION_X_POSITIVE,
    DIRECTION_Y_NEGATIVE,
    DIRECTION_Y_POSITIVE,
    DIRECTION_COUNT
};

// 点位节点：表示地图网格上的一个逻辑点位。
struct PointNode
{
    int x;
    int y;
    int z;
    int distance_x;
    int distance_y;
    int state;       // 点位状态
    int junction;    // 是否为转弯板（1 是，0 否），控制是否允许 y 方向通行
    int rssi;        // 无线信号强度（通常为负数，越接近 0 越强）
    bool has_rssi;   // 是否具备有效的 RSSI 数据
    bool blocked;    // 本次规划中是否禁止经过
};

// 图的边：表示从当前节点到邻接点的一条单向通道。
struct Edge
{
    int to;          // 邻接点在节点列表中的下标
    int cost;        // 两点之间的物理距离（移动代价）
    int direction;   // 从当前节点进入邻接点的逻辑方向
};

// 优先队列元素：用于 Dijkstra 和 A* 的最短路径优先队列。
struct QueueItem
{
    long long priority_distance; // A*为已走距离加启发值，Dijkstra等于已走距离
    long long distance;          // 从起点出发的实际已走距离
    int segments;                // 当前路径包含的连续直线段数量
    int node;                    // 当前节点下标
    int direction;               // 进入当前节点的方向
};

// 优先队列比较器：C++ std::priority_queue 默认是大顶堆，这里反转实现小顶堆，转换为最小优先队列。
// 比较优先级：priority → distance → node（字典序升序，取出最小元素）。
struct QueueCompare
{
    bool operator()(const QueueItem& left, const QueueItem& right) const
    {
        if (left.priority_distance != right.priority_distance)
            return left.priority_distance > right.priority_distance;
        if (left.segments != right.segments)
            return left.segments > right.segments;
        if (left.distance != right.distance)
            return left.distance > right.distance;
        if (left.node != right.node)
            return left.node > right.node;
        return left.direction > right.direction;
    }
};

// 把节点和进入方向组合为搜索状态下标。
static int StateIndex(int node, int direction)
{
    return node * DIRECTION_COUNT + direction;
}

// 实际距离优先；距离相同时，直线段数量更少者更优。
static bool IsBetterCost(long long distance, int segments,
                         long long old_distance, int old_segments)
{
    return distance < old_distance ||
           (distance == old_distance && segments < old_segments);
}

/**
 * @brief 将错误信息写入字符缓冲区，供 C 调用方读取。
 * @param text    输出字符串缓冲区
 * @param size    缓冲区大小（含 '\0'）
 * @param message 错误信息文本
 * @note  若缓冲区为空或 size 为 0，则直接返回，不执行任何操作。
 */
static void SetError(char* text, size_t size, const std::string& message)
{
    if (!text || size == 0)
        return;
    std::snprintf(text, size, "%s", message.c_str());
}

/**
 * @brief 将一行 CSV 文本按逗号分割成字段列表。
 * @param line 一行 CSV 原始文本
 * @return     分割后的字符串数组
 * @note  若行尾以逗号结束，则额外补一个空字符串字段，以正确处理末尾空列。
 */
static std::vector<std::string> SplitCsv(const std::string& line)
{
    std::vector<std::string> fields;
    std::string field;
    std::stringstream stream(line);

    while (std::getline(stream, field, ','))
        fields.push_back(field);
    if (!line.empty() && line[line.size() - 1] == ',')
        fields.push_back(std::string());
    return fields;
}

/**
 * @brief 将字符串安全解析为 int，支持十进制/十六进制前缀，带范围检查。
 * @param text   输入字符串
 * @param output 输出 int 值指针
 * @return       解析成功返回 true；空串、溢出或非数字返回 false
 */
static bool ParseInt(const std::string& text, int* output)
{
    char* end = NULL;
    long value;

    if (!output || text.empty())
        return false;
    errno = 0;
    value = std::strtol(text.c_str(), &end, 0);
    if (errno == ERANGE || end == text.c_str() || *end != '\0' ||
        value < INT_MIN || value > INT_MAX)
        return false;
    *output = static_cast<int>(value);
    return true;
}

/**
 * @brief 解析 "x/y/z" 格式的点位编码字符串。
 * @param code  编码文本（如 "12/34/5"）
 * @param x/y/z 分别输出三个坐标分量
 * @return      成功解析出三个整数返回 true；格式不符或有多余字符返回 false
 */
static bool ParseCode(const std::string& code, int* x, int* y, int* z)
{
    char tail;
    return x && y && z &&
           std::sscanf(code.c_str(), "%d/%d/%d%c", x, y, z, &tail) == 3;
}

/**
 * @brief 将三维坐标 (x, y, z) 压缩为 64 位唯一整数键，用于哈希查表。
 * @note  编码方式：z 占高 32 位，x 占中间 16 位，y 占低 16 位。
 *        各分量取值范围 0~255，不会发生冲突。
 */
static unsigned long long PointKey(int x, int y, int z)
{
    return (static_cast<unsigned long long>(static_cast<unsigned int>(z)) << 32) |
           (static_cast<unsigned long long>(static_cast<unsigned int>(x)) << 16) |
           static_cast<unsigned int>(y);
}

/**
 * @brief 对两个点位做字典序比较，优先比较 x，其次 y，最后 z。
 *        用于在 RSSI 和距离都相同时按坐标稳定排序。
 */
static bool CoordinateLess(const PointNode& left, const PointNode& right)
{
    if (left.x != right.x)
        return left.x < right.x;
    if (left.y != right.y)
        return left.y < right.y;
    return left.z < right.z;
}

// 获取两个相邻逻辑点之间的移动方向，非同层或非相邻点返回无方向。
static int DirectionBetween(const PointNode& start, const PointNode& end)
{
    if (start.z != end.z)
        return DIRECTION_NONE;
    if (start.y == end.y && end.x == start.x - 1)
        return DIRECTION_X_NEGATIVE;
    if (start.y == end.y && end.x == start.x + 1)
        return DIRECTION_X_POSITIVE;
    if (start.x == end.x && end.y == start.y - 1)
        return DIRECTION_Y_NEGATIVE;
    if (start.x == end.x && end.y == start.y + 1)
        return DIRECTION_Y_POSITIVE;
    return DIRECTION_NONE;
}

/**
 * @brief 计算两个点位之间的曼哈顿物理距离（基于 distance_x / distance_y）。
 * @return 曼哈顿距离值；若两点坐标相同或距离溢出，则返回 -1 表示非法。
 */
static int PhysicalDistance(const PointNode& left, const PointNode& right)
{
    long long dx = std::llabs(static_cast<long long>(left.distance_x) - right.distance_x);
    long long dy = std::llabs(static_cast<long long>(left.distance_y) - right.distance_y);
    long long distance = dx + dy;
    if (distance <= 0 || distance > INT_MAX)
        return -1;
    return static_cast<int>(distance);
}

/**
 * @brief A* 启发函数：计算当前点到目标点的曼哈顿距离估计值。
 *        使用曼哈顿距离保证启发函数可采纳（admissible）且一致（consistent）。
 */
static long long Heuristic(const PointNode& point, const PointNode& target)
{
    return std::llabs(static_cast<long long>(point.distance_x) - target.distance_x) +
           std::llabs(static_cast<long long>(point.distance_y) - target.distance_y);
}

/**
 * @brief 从 CSV 文件加载点位数据并构建节点列表与坐标索引。
 *
 * CSV 格式要求：
 *   本地任务使用前五列：xyz,distance_x,distance_y,state,junction。
 *   为兼容现有点位文件，也允许存在第六列；该列不参与指定目标的路径规划。
 *
 * 加载策略：
 *   - 严格校验表头与行格式，非法时通过 error 返回描述。
 *   - 仅加载与起点 (start_z) 同层的点位，忽略其他层。
 *   - 若 hasrack 为真且点位 state == 2，标记为 blocked（起点自身除外）。
 *   - 检测重复点位并拒绝加载。
 *
 * @param csv_file     CSV 文件路径
 * @param start_x/y/z  当前起始坐标，用于定位起点的数组下标
 * @param hasrack      是否有货架（触发阻塞逻辑）
 * @param nodes        输出：同层点位列表
 * @param index_by_key 输出：PointKey → 在 nodes 中的下标映射
 * @param start_index  输出：起点在 nodes 中的下标
 * @param error        输出：加载失败时的错误描述
 * @return             加载成功返回 true，失败返回 false
 */
static bool LoadCsv(const char* csv_file,
                    int start_x, int start_y, int start_z, int hasrack,
                    std::vector<PointNode>* nodes,
                    std::unordered_map<unsigned long long, int>* index_by_key,
                    int* start_index, std::string* error)
{
    std::ifstream input(csv_file);
    std::string line;
    std::unordered_map<unsigned long long, bool> all_codes;
    int line_no = 1;

    // 表头必须完全匹配约定格式，避免列含义发生错位
    if (!input.is_open())
    {
        *error = "无法打开点位 CSV";
        return false;
    }
    if (!std::getline(input, line))
    {
        *error = "点位 CSV 为空";
        return false;
    }
    if (line.size() >= 3 &&
        static_cast<unsigned char>(line[0]) == 0xEF &&
        static_cast<unsigned char>(line[1]) == 0xBB &&
        static_cast<unsigned char>(line[2]) == 0xBF)
    {
        line.erase(0, 3);
    }
    if (!line.empty() && line[line.size() - 1] == '\r')
        line.erase(line.size() - 1);
    size_t expected_cols = 0;
    if (line == "xyz,distance_x,distance_y,state,junction")
        expected_cols = 5;
    else if (line == "xyz,distance_x,distance_y,state,junction,RSSI")
        expected_cols = 6;
    else if (line == "xyz,distance_x,distance_y,state,junction,RSSI,pallet_id")
        expected_cols = 7;
    else if (line == "xyz,distance_x,distance_y,state,junction,RSSI,pallet_id,location")
        expected_cols = 8;
    else
    {
        *error = "CSV 表头缺少本地任务所需的五个字段";
        return false;
    }

    // 逐行解析点位，并检查数据范围、重复点位及可通行状态。
    while (std::getline(input, line))
    {
        std::vector<std::string> fields;
        PointNode node;
        unsigned long long key;
        int ignored_rssi = 0;
        int parsed_location = 0;

        ++line_no;
        if (!line.empty() && line[line.size() - 1] == '\r')
            line.erase(line.size() - 1);
        if (line.empty())
            continue;
        fields = SplitCsv(line);
        if (fields.size() != expected_cols ||
            !ParseCode(fields[0], &node.x, &node.y, &node.z) ||
            !ParseInt(fields[1], &node.distance_x) ||
            !ParseInt(fields[2], &node.distance_y) ||
            !ParseInt(fields[3], &node.state) ||
            !ParseInt(fields[4], &node.junction))
        {
            std::ostringstream message;
            message << "CSV 第 " << line_no << " 行格式非法";
            *error = message.str();
            return false;
        }
        if (node.x <= 0 || node.x > UCHAR_MAX ||
            node.y <= 0 || node.y > UCHAR_MAX ||
            node.z <= 0 || node.z > UCHAR_MAX ||
            node.distance_x < 0 || node.distance_y < 0 ||
            (node.state != 0 && node.state != 1 && node.state != 2) ||
            (node.junction != 0 && node.junction != 1))
        {
            std::ostringstream message;
            message << "CSV 第 " << line_no << " 行坐标、距离、state 或 junction 取值非法";
            *error = message.str();
            return false;
        }
        if (expected_cols >= 8 &&
            (!ParseInt(fields[7], &parsed_location) ||
             (parsed_location != 0 && parsed_location != 1)))
        {
            std::ostringstream message;
            message << "CSV 第 " << line_no << " 行 location 取值非法";
            *error = message.str();
            return false;
        }

        node.has_rssi = fields.size() >= 6 && !fields[5].empty();
        if (node.has_rssi && !ParseInt(fields[5], &ignored_rssi))
        {
            std::ostringstream message;
            message << "CSV 第 " << line_no << " 行 RSSI 非法";
            *error = message.str();
            return false;
        }
        node.rssi = ignored_rssi;
        /* 载货时绕开所有非空点位（含 state==1 PES 预约态与 state==2 有货态）。 */
        node.blocked = hasrack && node.state != 0 &&
                       !(node.x == start_x && node.y == start_y && node.z == start_z);

        key = PointKey(node.x, node.y, node.z);
        if (all_codes.find(key) != all_codes.end())
        {
            std::ostringstream message;
            message << "CSV 第 " << line_no << " 行点位重复";
            *error = message.str();
            return false;
        }
        all_codes[key] = true;

        if (node.z == start_z)
        {
            int index = static_cast<int>(nodes->size());
            nodes->push_back(node);
            (*index_by_key)[key] = index;
        }
    }

    std::unordered_map<unsigned long long, int>::const_iterator found =
        index_by_key->find(PointKey(start_x, start_y, start_z));
    if (found == index_by_key->end())
    {
        *error = "当前点位不在 CSV 当前层中";
        return false;
    }
    *start_index = found->second;
    return true;
}

/**
 * @brief 基于节点列表构建四方向邻接图。
 *
 * 搜索四个方向（上/下/左/右）的相邻节点，满足以下条件才建立边：
 *   1. 邻接点在 nodes 中存在且未被 blocked。
 *   2. y 方向（上下）仅当两端均为转弯板（junction == 1）时允许通行。
 *   3. 移动方向必须与物理距离坐标一致（同一行 distance_y 相同；同一列 distance_x 相同）。
 *
 * @param nodes         同层点位列表
 * @param index_by_key  PointKey → nodes 下标映射
 * @param graph         输出：邻接表（graph[i] 为节点 i 的所有出边）
 * @param error         输出：构建失败时的错误描述
 * @return              构建成功返回 true，失败返回 false
 */
static bool BuildGraph(const std::vector<PointNode>& nodes,
                       const std::unordered_map<unsigned long long, int>& index_by_key,
                       std::vector<std::vector<Edge> >* graph,
                       std::string* error)
{
    static const int offsets[4][2] = {{-1, 0}, {1, 0}, {0, -1}, {0, 1}}; // 四个方向偏移量：左/右/下/上
    graph->assign(nodes.size(), std::vector<Edge>());

    for (size_t i = 0; i < nodes.size(); ++i)
    {
        if (nodes[i].blocked)
            continue;
        for (int direction = 0; direction < 4; ++direction)
        {
            int next_x = nodes[i].x + offsets[direction][0];
            int next_y = nodes[i].y + offsets[direction][1];
            std::unordered_map<unsigned long long, int>::const_iterator found =
                index_by_key.find(PointKey(next_x, next_y, nodes[i].z));
            if (found == index_by_key.end() || nodes[found->second].blocked)
                continue;

            // y方向只有转弯板整行允许通行。
            if (offsets[direction][1] != 0 &&
                (nodes[i].junction != 1 || nodes[found->second].junction != 1))
                continue;

            // 点位方向必须与物理距离坐标一致。
            if ((offsets[direction][0] != 0 &&
                 nodes[i].distance_y != nodes[found->second].distance_y) ||
                (offsets[direction][1] != 0 &&
                 nodes[i].distance_x != nodes[found->second].distance_x))
            {
                *error = "相邻点的逻辑方向与物理距离坐标不一致";
                return false;
            }

            int cost = PhysicalDistance(nodes[i], nodes[found->second]);
            if (cost <= 0)
            {
                *error = "相邻点的物理距离必须大于 0";
                return false;
            }
            int move_direction = DirectionBetween(nodes[i], nodes[found->second]);
            if (move_direction == DIRECTION_NONE)
            {
                *error = "相邻点的逻辑方向非法";
                return false;
            }
            Edge edge = {found->second, cost, move_direction};
            (*graph)[i].push_back(edge);
        }
    }
    return true;
}

/**
 * @brief 使用优先队列优化的 Dijkstra 算法，计算从起点到所有节点的最短距离。
 *
 * 用于 ChooseTarget 阶段：计算到各点的最短距离，并在距离相同时统计最少直线段数。
 *
 * @param graph    邻接表
 * @param start    起点下标
 * @param distance 输出：起点到各节点的最短距离，不可达节点值为 kInfinity
 * @param segments 输出：对应最短距离下的最少直线段数
 */
static void Dijkstra(const std::vector<std::vector<Edge> >& graph, int start,
                     std::vector<long long>* distance,
                     std::vector<int>* segments)
{
    std::priority_queue<QueueItem, std::vector<QueueItem>, QueueCompare> queue;
    std::vector<long long> state_distance(graph.size() * DIRECTION_COUNT, kInfinity);
    std::vector<int> state_segments(graph.size() * DIRECTION_COUNT, kSegmentInfinity);
    int start_state = StateIndex(start, DIRECTION_NONE);

    state_distance[start_state] = 0;
    state_segments[start_state] = 0;
    queue.push(QueueItem{0, 0, 0, start, DIRECTION_NONE});

    while (!queue.empty())
    {
        QueueItem current = queue.top();
        queue.pop();
        int current_state = StateIndex(current.node, current.direction);
        if (current.distance != state_distance[current_state] ||
            current.segments != state_segments[current_state])
            continue;
        for (size_t i = 0; i < graph[current.node].size(); ++i)
        {
            const Edge& edge = graph[current.node][i];
            long long next_distance = current.distance + edge.cost;
            int next_segments = current.segments +
                                (current.direction == DIRECTION_NONE ||
                                 current.direction != edge.direction ? 1 : 0);
            int next_state = StateIndex(edge.to, edge.direction);
            if (IsBetterCost(next_distance, next_segments,
                             state_distance[next_state], state_segments[next_state]))
            {
                state_distance[next_state] = next_distance;
                state_segments[next_state] = next_segments;
                queue.push(QueueItem{next_distance, next_distance, next_segments,
                                     edge.to, edge.direction});
            }
        }
    }

    distance->assign(graph.size(), kInfinity);
    segments->assign(graph.size(), kSegmentInfinity);
    for (size_t node = 0; node < graph.size(); ++node)
    {
        for (int direction = 0; direction < DIRECTION_COUNT; ++direction)
        {
            int state = StateIndex(static_cast<int>(node), direction);
            if (IsBetterCost(state_distance[state], state_segments[state],
                             (*distance)[node], (*segments)[node]))
            {
                (*distance)[node] = state_distance[state];
                (*segments)[node] = state_segments[state];
            }
        }
    }
}

/**
 * @brief 在可达节点中选择最佳网络自恢复目标点。
 *
 * 选择优先级（从高到低）：
 *   1. RSSI 最大（越接近 0 信号越强）。
 *   2. RSSI 相同时，选择距离最短的点。
 *   3. RSSI 和距离均相同时，选择直线段数量更少的点。
 *   4. 以上均相同时，按坐标字典序稳定排序。
 *
 * 排除条件：起点自身、被 blocked 的点、无 RSSI 数据、不可达的点。
 *
 * @param nodes        点位列表
 * @param distance     从起点到各点的最短距离
 * @param start_index  起点下标（不参与目标选择）
 * @return             最优目标点下标；无合适目标返回 -1
 */
static int ChooseTarget(const std::vector<PointNode>& nodes,
                        const std::vector<long long>& distance,
                        const std::vector<int>& segments,
                        int start_index)
{
    int best = -1;
    for (size_t i = 0; i < nodes.size(); ++i)
    {
        // 当前点已经发生断网，只作为路径起点，不再作为自恢复目标。
        if (static_cast<int>(i) == start_index)
            continue;
        if (nodes[i].blocked || !nodes[i].has_rssi || distance[i] == kInfinity)
            continue;

        // RSSI通常为负数，数值越大、越接近0，表示信号越强。
        if (best < 0 || nodes[i].rssi > nodes[best].rssi ||
            (nodes[i].rssi == nodes[best].rssi && distance[i] < distance[best]) ||
            (nodes[i].rssi == nodes[best].rssi && distance[i] == distance[best] &&
             segments[i] < segments[best]) ||
            (nodes[i].rssi == nodes[best].rssi && distance[i] == distance[best] &&
             segments[i] == segments[best] &&
             CoordinateLess(nodes[i], nodes[best])))
        {
            best = static_cast<int>(i);
        }
    }
    return best;
}

/**
 * @brief A* 寻路算法，在已确定起点和目标点后计算具体的最短路径。
 *
 * 使用曼哈顿距离作为启发函数，保证最优解。
 * 返回的路径从起点开始、以目标点结束（含两端点）。
 *
 * @param nodes       点位列表（用于启发函数）
 * @param graph       邻接表
 * @param start       起点下标
 * @param target      目标点下标
 * @param output_path 输出：路径上各节点的下标序列
 * @return            找到路径返回 true；不可达返回 false
 */
static bool AStar(const std::vector<PointNode>& nodes,
                  const std::vector<std::vector<Edge> >& graph,
                  int start, int target,
                  std::vector<int>* output_path)
{
    std::priority_queue<QueueItem, std::vector<QueueItem>, QueueCompare> queue;
    std::vector<long long> distance(graph.size() * DIRECTION_COUNT, kInfinity);
    std::vector<int> segments(graph.size() * DIRECTION_COUNT, kSegmentInfinity);
    std::vector<int> previous_state(graph.size() * DIRECTION_COUNT, -1);
    int start_state = StateIndex(start, DIRECTION_NONE);

    distance[start_state] = 0;
    segments[start_state] = 0;
    queue.push(QueueItem{Heuristic(nodes[start], nodes[target]),
                         0, 0, start, DIRECTION_NONE});

    while (!queue.empty())
    {
        QueueItem current = queue.top();
        queue.pop();
        int current_state = StateIndex(current.node, current.direction);
        if (current.distance != distance[current_state] ||
            current.segments != segments[current_state])
            continue;
        for (size_t i = 0; i < graph[current.node].size(); ++i)
        {
            const Edge& edge = graph[current.node][i];
            long long next_distance = current.distance + edge.cost;
            int next_segments = current.segments +
                                (current.direction == DIRECTION_NONE ||
                                 current.direction != edge.direction ? 1 : 0);
            int next_state = StateIndex(edge.to, edge.direction);
            if (IsBetterCost(next_distance, next_segments,
                             distance[next_state], segments[next_state]))
            {
                distance[next_state] = next_distance;
                segments[next_state] = next_segments;
                previous_state[next_state] = current_state;
                queue.push(QueueItem{
                    next_distance + Heuristic(nodes[edge.to], nodes[target]),
                    next_distance, next_segments, edge.to, edge.direction});
            }
        }
    }

    int target_state = -1;
    for (int direction = 1; direction < DIRECTION_COUNT; ++direction)
    {
        int state = StateIndex(target, direction);
        if (target_state < 0 ||
            IsBetterCost(distance[state], segments[state],
                         distance[target_state], segments[target_state]))
        {
            target_state = state;
        }
    }
    if (target_state < 0 || distance[target_state] == kInfinity)
        return false;

    output_path->clear();
    for (int state = target_state; state >= 0; state = previous_state[state])
    {
        int node = state / DIRECTION_COUNT;
        output_path->push_back(node);
        if (state == start_state)
            break;
    }
    if (output_path->empty() || output_path->back() != start)
        return false;
    std::reverse(output_path->begin(), output_path->end());
    return true;
}

// 将完整相邻点路径压缩为直线段关键点，转弯或掉头位置必须保留。
static bool CompressPath(const std::vector<PointNode>& nodes,
                         const std::vector<int>& path,
                         std::vector<int>* waypoints)
{
    if (!waypoints || path.size() < 2)
        return false;

    waypoints->clear();
    waypoints->push_back(path.front());
    int current_direction = DirectionBetween(nodes[path[0]], nodes[path[1]]);
    if (current_direction == DIRECTION_NONE)
        return false;

    for (size_t i = 1; i + 1 < path.size(); ++i)
    {
        int next_direction = DirectionBetween(nodes[path[i]], nodes[path[i + 1]]);
        if (next_direction == DIRECTION_NONE)
            return false;
        if (next_direction != current_direction)
        {
            waypoints->push_back(path[i]);
            current_direction = next_direction;
        }
    }

    waypoints->push_back(path.back());
    return true;
}

// 将内部节点下标路径复制到C接口结果中；两种规划入口共用同一内存契约。
static int FillPlanResult(const std::vector<PointNode>& nodes,
                          const std::vector<int>& path,
                          const std::vector<int>& waypoints,
                          int target_index,
                          long long total_distance,
                          RecoveryPlanResult* out_result,
                          char* error_text, size_t error_text_size)
{
    out_result->points = static_cast<RecoveryPathPoint*>(
        std::calloc(path.size(), sizeof(RecoveryPathPoint)));
    if (!out_result->points)
    {
        SetError(error_text, error_text_size, "分配路径内存失败");
        return RECOVERY_PLAN_NO_MEMORY;
    }
    out_result->waypoints = static_cast<RecoveryPathPoint*>(
        std::calloc(waypoints.size(), sizeof(RecoveryPathPoint)));
    if (!out_result->waypoints)
    {
        RecoveryPlanner_FreeResult(out_result);
        SetError(error_text, error_text_size, "分配执行关键点内存失败");
        return RECOVERY_PLAN_NO_MEMORY;
    }

    out_result->count = path.size();
    out_result->waypoint_count = waypoints.size();
    out_result->target_rssi = nodes[target_index].has_rssi ?
                              nodes[target_index].rssi : kRssiUnavailable;
    out_result->total_distance = total_distance;
    for (size_t i = 0; i < path.size(); ++i)
    {
        const PointNode& node = nodes[path[i]];
        out_result->points[i].x = node.x;
        out_result->points[i].y = node.y;
        out_result->points[i].z = node.z;
        out_result->points[i].junction = node.junction;
    }
    for (size_t i = 0; i < waypoints.size(); ++i)
    {
        const PointNode& node = nodes[waypoints[i]];
        out_result->waypoints[i].x = node.x;
        out_result->waypoints[i].y = node.y;
        out_result->waypoints[i].z = node.z;
        out_result->waypoints[i].junction = node.junction;
    }
    return RECOVERY_PLAN_OK;
}

} // namespace 

/**
 * @brief C 接口：执行一次自恢复路径规划。
 *
 * 整体流程：
 *   step 1. 校验入参合法性。
 *   step 2. LoadCsv  → 加载并校验 CSV，构建同层节点列表。
 *   step 3. BuildGraph → 构建邻接图。
 *   step 4. Dijkstra  → 计算从起点到所有节点的最短距离。
 *   step 5. ChooseTarget → 按 RSSI 优先原则选择最优目标点。
 *   step 6. AStar     → 计算起点到目标点的具体路径。
 *   step 7. 将结果填充到 out_result，调用方用完后须调用 RecoveryPlanner_FreeResult 释放。
 *
 * @param csv_file        点位 CSV 文件路径
 * @param start_x/y/z     当前所在位置（逻辑坐标）
 * @param hasrack         是否载货（非0为真）
 * @param out_result      输出：规划结果（路径点、RSSI、总距离）
 * @param error_text      输出：错误信息文本缓冲区
 * @param error_text_size 缓冲区字节数
 * @return                规划成功返回 RECOVERY_PLAN_OK（0），失败返回负值错误码。
 */
extern "C" int RecoveryPlanner_Plan(const char* csv_file,
                                     int start_x, int start_y, int start_z,
                                     int hasrack,
                                     RecoveryPlanResult* out_result,
                                     char* error_text, size_t error_text_size)
{
    // step 1.参数校验
    if (error_text && error_text_size > 0)
        error_text[0] = '\0';
    if (!csv_file || !*csv_file || !out_result ||
        start_x <= 0 || start_x > UCHAR_MAX ||
        start_y <= 0 || start_y > UCHAR_MAX ||
        start_z <= 0 || start_z > UCHAR_MAX)
    {
        SetError(error_text, error_text_size, "规划参数非法");
        return RECOVERY_PLAN_INVALID_ARGUMENT;
    }
    std::memset(out_result, 0, sizeof(*out_result));

    try
    {
        std::vector<PointNode> nodes;
        std::unordered_map<unsigned long long, int> index_by_key;
        std::vector<std::vector<Edge> > graph;
        std::vector<long long> distances;
        std::vector<int> segment_counts;
        std::vector<int> path;
        std::vector<int> waypoints;
        std::string error;
        int start_index = -1;

        // step 2.加载并校验 CSV，构建同层节点列表
        if (!LoadCsv(csv_file, start_x, start_y, start_z, hasrack != 0,
                     &nodes, &index_by_key, &start_index, &error))
        {
            SetError(error_text, error_text_size, error);
            return error.find("当前点位") != std::string::npos ?
                   RECOVERY_PLAN_START_NOT_FOUND : RECOVERY_PLAN_INVALID_CSV;
        }
        LOG_INFO("[recovery_planner] 起点=%d/%d/%d, hasrack=%d, 同层节点数=%zu",
                 start_x, start_y, start_z, hasrack, nodes.size());

        // step 3.构建邻接图
        if (!BuildGraph(nodes, index_by_key, &graph, &error))
        {
            SetError(error_text, error_text_size, error);
            return RECOVERY_PLAN_INVALID_CSV;
        }

        // step 4.计算从起点到所有节点的最短距离 Dijkstra
        Dijkstra(graph, start_index, &distances, &segment_counts);

        // step 5. ChooseTarget → 按 RSSI 优先原则选择最优目标点
        int target_index = ChooseTarget(nodes, distances, segment_counts, start_index);
        if (target_index < 0)
        {
            SetError(error_text, error_text_size, "没有带有效 RSSI 的可达目标点");
            return RECOVERY_PLAN_NO_TARGET;
        }
        LOG_INFO("[recovery_planner] 最优目标: %d/%d/%d, RSSI=%d, 距离=%lld, 直线段=%d",
                 nodes[target_index].x, nodes[target_index].y, nodes[target_index].z,
                 nodes[target_index].rssi, distances[target_index],
                 segment_counts[target_index]);

        // step 6. AStar → 计算起点到目标点的具体路径
        if (!AStar(nodes, graph, start_index, target_index, &path))
        {
            SetError(error_text, error_text_size, "A* 未找到目标路径");
            return RECOVERY_PLAN_NO_PATH;
        }

        // 完整相邻路径用于安全校验，执行时只使用转弯点和终点。
        if (!CompressPath(nodes, path, &waypoints))
        {
            SetError(error_text, error_text_size, "完整路径无法压缩为直线段");
            return RECOVERY_PLAN_INTERNAL_ERROR;
        }
        // 压缩后的移动段数必须与搜索阶段统计的最优直线段数一致。
        if (waypoints.size() - 1 !=
            static_cast<size_t>(segment_counts[target_index]))
        {
            SetError(error_text, error_text_size, "路径压缩结果与搜索代价不一致");
            return RECOVERY_PLAN_INTERNAL_ERROR;
        }

        // step 7. 将结果填充到 out_result
        return FillPlanResult(nodes, path, waypoints, target_index,
                              distances[target_index], out_result,
                              error_text, error_text_size);
    }
    catch (const std::bad_alloc&)
    {
        RecoveryPlanner_FreeResult(out_result);
        SetError(error_text, error_text_size, "C++ 规划器内存不足");
        return RECOVERY_PLAN_NO_MEMORY;
    }
    catch (...)
    {
        RecoveryPlanner_FreeResult(out_result);
        SetError(error_text, error_text_size, "C++ 规划器发生未知异常");
        return RECOVERY_PLAN_INTERNAL_ERROR;
    }
}

/*
 * 规划到调用方指定的同层目标点，不参与RSSI目标筛选。
 * 先确认目标存在且可通行，再计算并压缩为车辆可执行的直线段。
 */
extern "C" int RecoveryPlanner_PlanToTarget(
    const char* csv_file,
    int start_x, int start_y, int start_z,
    int hasrack,
    int target_x, int target_y, int target_z,
    RecoveryPlanResult* out_result,
    char* error_text, size_t error_text_size)
{
    // Step 1：检查起终点坐标和层号，失败时不读取地图。
    if (error_text && error_text_size > 0)
        error_text[0] = '\0';
    if (!csv_file || !*csv_file || !out_result ||
        start_x <= 0 || start_x > UCHAR_MAX ||
        start_y <= 0 || start_y > UCHAR_MAX ||
        start_z <= 0 || start_z > UCHAR_MAX ||
        target_x <= 0 || target_x > UCHAR_MAX ||
        target_y <= 0 || target_y > UCHAR_MAX ||
        target_z <= 0 || target_z > UCHAR_MAX ||
        target_z != start_z)
    {
        SetError(error_text, error_text_size,
                 target_z != start_z ? "指定目标与起点不在同一层" : "规划参数非法");
        return RECOVERY_PLAN_INVALID_ARGUMENT;
    }
    std::memset(out_result, 0, sizeof(*out_result));

    try
    {
        std::vector<PointNode> nodes;
        std::unordered_map<unsigned long long, int> index_by_key;
        std::vector<std::vector<Edge> > graph;
        std::vector<long long> distances;
        std::vector<int> segment_counts;
        std::vector<int> path;
        std::vector<int> waypoints;
        std::string error;
        int start_index = -1;

        // Step 2：加载当前层地图，并确认指定目标存在且没有被阻塞。
        if (!LoadCsv(csv_file, start_x, start_y, start_z, hasrack != 0,
                     &nodes, &index_by_key, &start_index, &error))
        {
            SetError(error_text, error_text_size, error);
            return error.find("当前点位") != std::string::npos ?
                   RECOVERY_PLAN_START_NOT_FOUND : RECOVERY_PLAN_INVALID_CSV;
        }

        std::unordered_map<unsigned long long, int>::const_iterator target_found =
            index_by_key.find(PointKey(target_x, target_y, target_z));
        if (target_found == index_by_key.end())
        {
            SetError(error_text, error_text_size, "指定目标点不在 CSV 当前层中");
            return RECOVERY_PLAN_TARGET_NOT_FOUND;
        }
        int target_index = target_found->second;
        if (nodes[target_index].blocked)
        {
            SetError(error_text, error_text_size, "指定目标点在当前载货状态下不可通行");
            return RECOVERY_PLAN_TARGET_BLOCKED;
        }
        // Step 3：构建邻接图并确认指定目标可达。
        if (!BuildGraph(nodes, index_by_key, &graph, &error))
        {
            SetError(error_text, error_text_size, error);
            return RECOVERY_PLAN_INVALID_CSV;
        }

        Dijkstra(graph, start_index, &distances, &segment_counts);
        if (distances[target_index] == kInfinity)
        {
            SetError(error_text, error_text_size, "指定目标点不可达");
            return RECOVERY_PLAN_NO_PATH;
        }

        // Step 4：生成到目标的路径，并压缩为直线行驶段。
        if (start_index == target_index)
        {
            path.push_back(start_index);
            waypoints.push_back(start_index);
        }
        else
        {
            if (!AStar(nodes, graph, start_index, target_index, &path))
            {
                SetError(error_text, error_text_size, "A* 未找到指定目标路径");
                return RECOVERY_PLAN_NO_PATH;
            }
            if (!CompressPath(nodes, path, &waypoints))
            {
                SetError(error_text, error_text_size, "指定目标路径无法压缩为直线段");
                return RECOVERY_PLAN_INTERNAL_ERROR;
            }
            if (waypoints.size() - 1 !=
                static_cast<size_t>(segment_counts[target_index]))
            {
                SetError(error_text, error_text_size, "指定目标路径压缩结果与搜索代价不一致");
                return RECOVERY_PLAN_INTERNAL_ERROR;
            }
        }

        LOG_INFO("[recovery_planner] 定点规划: %d/%d/%d -> %d/%d/%d, hasrack=%d, distance=%lld",
                 start_x, start_y, start_z, target_x, target_y, target_z,
                 hasrack, distances[target_index]);
        return FillPlanResult(nodes, path, waypoints, target_index,
                              distances[target_index], out_result,
                              error_text, error_text_size);
    }
    catch (const std::bad_alloc&)
    {
        RecoveryPlanner_FreeResult(out_result);
        SetError(error_text, error_text_size, "C++ 定点规划器内存不足");
        return RECOVERY_PLAN_NO_MEMORY;
    }
    catch (...)
    {
        RecoveryPlanner_FreeResult(out_result);
        SetError(error_text, error_text_size, "C++ 定点规划器发生未知异常");
        return RECOVERY_PLAN_INTERNAL_ERROR;
    }
}

/**
 * @brief C 接口：释放 RecoveryPlanner_Plan 分配的路径点内存，并将结构体清零。
 * @param result 规划结果指针，NULL 则直接返回。
 */
extern "C" void RecoveryPlanner_FreeResult(RecoveryPlanResult* result)
{
    if (!result)
        return;
    std::free(result->points);
    std::free(result->waypoints);
    std::memset(result, 0, sizeof(*result));
}
