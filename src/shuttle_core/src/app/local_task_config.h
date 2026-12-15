#ifndef LOCAL_TASK_CONFIG_H
#define LOCAL_TASK_CONFIG_H

#ifdef __cplusplus
extern "C" {
#endif

#define LOCAL_TASK_CONFIG_FILE "config/local_task.conf"

/* 重置为默认配置：execute_enable=1, db_sync_write_enable=0, handover_points=1/1/1。
 * 非货位/禁放点统一由数据库 gb_resource_position.location=0 控制，不再硬编码保留通道点。 */
void LocalTaskConfig_ResetDefaults(void);

/* 加载 key=value 配置文件；path 为 NULL 时使用默认路径。
 * 文件不存在时静默保留默认值并返回 1；格式非法时打印日志、保留默认值并返回 0。 */
int LocalTaskConfig_Load(const char* path);

/* 本地任务真实执行开关：1 允许真实动作，0 仅规划不动作。 */
int LocalTaskConfig_IsExecutionEnabled(void);
void LocalTaskConfig_SetExecutionEnabled(int enabled);

/* 本地任务取/放货完成后是否将 state 与 barcode 写回 MySQL。 */
int LocalTaskConfig_IsDbSyncWriteEnabled(void);
void LocalTaskConfig_SetDbSyncWriteEnabled(int enabled);

/* 判断指定点位是否为配置的固定交接点（不允许当作普通存储货位）。 */
int LocalTaskConfig_IsHandoverPoint(int x, int y, int z);

/* 按楼层 z 查找对应的出库交接点；未配置该层交接点时返回 0。 */
int LocalTaskConfig_GetHandoverPointForLayer(int z, int* out_x, int* out_y);

/* 供单元测试动态覆盖交接点列表（逗号分隔的 x/y/z 列表）。 */
int LocalTaskConfig_SetHandoverPoints(const char* handover_csv);

#ifdef __cplusplus
}
#endif

#endif // LOCAL_TASK_CONFIG_H
