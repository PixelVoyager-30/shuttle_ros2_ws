#ifndef POSITION_DATA_STORE_H
#define POSITION_DATA_STORE_H

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define POSITION_DATA_RSSI_INVALID (-999)

typedef enum {
    POSITION_DATA_OK = 0,
    POSITION_DATA_BUSY_RESERVED = 2,
    POSITION_DATA_IO_RETRYABLE = 3,
    POSITION_DATA_INVALID_DATA = 4,
    POSITION_DATA_TOPOLOGY_CHANGED = 5,
    POSITION_DATA_NOT_INITIALIZED = 6,
    POSITION_DATA_PERSISTENCE_FAILED = 7
} PositionDataResult;

typedef struct {
    int enabled;
    int write_enabled;
    int db_port;
    char db_host[128];
    char db_user[128];
    char db_password[256];
    char db_name[128];
    char db_table[128];
    char point_query[2048];
} PositionDataDbConfig;

/* 配置 MySQL 连接参数（空或 enabled=0 表示关闭数据库同步）。 */
void PositionDataConfigureDb(const PositionDataDbConfig* cfg);
int PositionDataIsDbConfigured(void);

/* 仅从本地 CSV 加载点位表（兼容 5/6/7/8 列）；文件缺失静默返回 0。 */
int PositionDataInitFromCsv(const char* csv_file);

/* 启动初始化：若已配置 DB 则先查库同步并复用旧 CSV 的 RSSI，失败时回退本地 CSV。 */
int PositionDataInitOrSync(const char* csv_file);

/* 若尚未初始化且本地 CSV 已存在，则热加载本地 CSV（供运行期新放入表单时自动接管）。 */
int PositionDataEnsureInitializedFromCsv(const char* csv_file);

int PositionDataIsInitialized(void);
void PositionDataClose(void);

/* 判断指定点位是否存在于当前点位表中。 */
int PositionDataHasPoint(unsigned int x, unsigned int y, unsigned int z);

/* 标记本地任务是否处于执行窗口内（执行期间阻止后台定时刷库覆盖货位提交）。 */
void PositionDataSetLocalTaskActive(int active);

/* 从 MySQL 同步点位或货位状态：
 * only_states=0 全量重建点位表并合并历史 RSSI；
 * only_states=1 仅刷新 state 与 barcode（后台定时刷新调用，本地任务执行中会自动跳过）。 */
int PositionDataSyncFromDb(int only_states);

/* 本地任务接单/载货规划前显式从 MySQL 拉取最新 state 与 barcode；
 * 未配置 DB 时直接返回 1；DB 暂不可达时打告警并返回 0（调用方可按本地 CSV 兜底或报错）。 */
int PositionDataSyncBeforeLocalTask(void);

/* 仅更新指定点位的 RSSI 列并原子落盘，绝不修改 state 与 pallet_id。 */
int PositionDataUpdateRssi(unsigned int x, unsigned int y, unsigned int z, int rssi);

/* PES 物理取/放货完成后顺手更新本车本地 CSV 缓存（不写 MySQL，避免与 PES 双写）。 */
void PositionDataRecordPesAction(unsigned int x, unsigned int y, unsigned int z, int is_pickup);

/* ===== 以下为本地任务原有核心契约接口（保持签名不变） ===== */

/* 热加载本地任务使用的 state 和托盘绑定；采样 RSSI 保留内存值。 */
PositionDataResult PositionDataReloadStatesDetailed(void);
PositionDataResult PositionDataCheckStorageWritable(void);
const char* PositionDataResultText(PositionDataResult result);

int PositionDataGetPointState(unsigned int x, unsigned int y, unsigned int z,
                              int* out_state, int* out_junction);
/* 查询点位是否为数据库允许放货的合法储位（location=1 允许，0 禁止）。 */
int PositionDataGetPointLocation(unsigned int x, unsigned int y, unsigned int z,
                                 int* out_location);
int PositionDataUpdatePointState(unsigned int x, unsigned int y, unsigned int z,
                                 int expected_state, int new_state);

/* 原子读取/更新点位 state 与托盘号；空字符串表示该点未绑定托盘。
 * 当开启数据库写回且已配置 DB 时，UpdatePointBinding 会同步 UPDATE gb_resource_position。 */
int PositionDataGetPointBinding(unsigned int x, unsigned int y, unsigned int z,
                                int* out_state, int* out_junction,
                                char* out_pallet_id, size_t pallet_id_size);
int PositionDataUpdatePointBinding(unsigned int x, unsigned int y, unsigned int z,
                                   int expected_state, const char* expected_pallet_id,
                                   int new_state, const char* new_pallet_id);

int PositionDataReservePointState(unsigned int x, unsigned int y, unsigned int z,
                                  int expected_state);
void PositionDataReleasePointStateReservation(unsigned int x, unsigned int y,
                                              unsigned int z);

#ifdef __cplusplus
}
#endif

#endif
