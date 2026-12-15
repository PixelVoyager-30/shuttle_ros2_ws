#ifndef DISTANCE_CALCULATOR_H
#define DISTANCE_CALCULATOR_H

#ifdef __cplusplus
extern "C" {
#endif

extern const char* local_file;

/**
 * @brief 绑定并校验本地点位 CSV
 *
 * 本模块只读取 rssi_collector 维护的本地 CSV，不连接数据库。
 * 初始化时会检查 CSV 是否存在、表头是否正确，以及每一行的数据格式是否合法。
 *
 * 当前要求的固定表头为：
 * xyz,distance_x,distance_y,state,junction,RSSI
 *
 * 其中：
 * - xyz 不能为空
 * - distance_x、distance_y、state、junction 必须为整数
 * - RSSI 可以为空，也可以是整数
 *
 * 说明：
 * - 重新初始化时会先清空旧绑定状态。
 * - 初始化失败后模块保持未绑定状态。
 *
 * @param local_file 本地 CSV 路径
 * @return 1 成功，0 失败
 */
int DistanceInitLocal(const char* local_file);

/**
 * @brief 查询指定点位的距离坐标
 *
 * 根据点位编码 xyz，从本地 CSV 中读取该点位的 distance_x 和 distance_y。
 *
 * @param point_code 点位编码，格式如 "1/2/1"
 * @param distance_x 输出该点位的 distance_x
 * @param distance_y 输出该点位的 distance_y
 * @return 1 成功，0 失败
 */
int QueryPointLocal(const char* point_code, int* distance_x, int* distance_y);

/**
 * @brief 计算两个点位之间的直线通道距离
 *
 * 当前实现只支持两个点位位于同一行或同一列的场景：
 * - 如果 distance_x 相同，则返回 distance_y 的差值绝对值
 * - 如果 distance_y 相同，则返回 distance_x 的差值绝对值
 * - 其他情况返回 -1
 *
 * @param point1 点位 1，格式如 "1/2/1"
 * @param point2 点位 2，格式如 "1/3/1"
 * @return >=0 表示距离(mm)，-1 表示查询失败或两点不在同一直线
 */
int GetDistanceFromLocal(const char* point1, const char* point2);

/**
 * @brief 检查当前是否已经绑定可用的本地地图 CSV
 *
 * @return 1 可用，0 不可用
 */
int IsDistanceMapAvailable(void);

/**
 * @brief 关闭距离模块
 *
 * 当前实现会清空已绑定的本地 CSV 路径，并释放行缓存和遍历状态。
 */
void DistanceClose(void);

/**
 * @brief 统计地图边界
 *
 * 扫描整个本地 CSV，统计所有点位中的最大 X、最大 Y、最大 Z。
 * 同时会缓存每一行(Y)对应的最大 X，供遍历逻辑使用。
 *
 * 说明：
 * - 行缓存会按实际扫描到的最大 Y 动态扩展
 *
 * @param max_x 输出全局最大 X
 * @param max_y 输出全局最大 Y
 * @param max_z 输出全局最大 Z
 * @return 1 成功，0 失败
 */
int GetMapBounds(int* max_x, int* max_y, int* max_z);

/**
 * @brief 获取指定 Y 行的最大 X
 *
 * 该值来自 GetMapBounds() 扫描 CSV 后建立的动态缓存。
 *
 * @param y 行号，即 Y 坐标
 * @return 该行最大 X；如果无效或未找到则返回 0
 */
int GetRowMaxX(int y);

/**
 * @brief 根据当前点位计算遍历路径中的下一点
 *
 * 遍历逻辑依赖当前 CSV 中的地图形状，并保留当前项目已有的穿梭车遍历规则，
 * 包括第 2 行的特殊处理和总行数限制。
 *
 * 注意：
 * - 本函数不是纯计算函数，结果还依赖模块内部记录的上一次遍历位置
 * - 适用于连续遍历调用场景
 * - DistanceInitLocal() 和 DistanceClose() 会重置内部遍历状态
 *
 * @param x 当前点位 X
 * @param y 当前点位 Y
 * @param z 当前点位 Z
 * @param next_x 输出下一点 X
 * @param next_y 输出下一点 Y
 * @param next_z 输出下一点 Z
 */
void search_next_point(int x, int y, int z,
                       int* next_x, int* next_y, int* next_z);

#ifdef __cplusplus
}
#endif

#endif
