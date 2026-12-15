#ifndef RSSI_COLLECTOR_H
#define RSSI_COLLECTOR_H

#ifdef __cplusplus
extern "C" {
#endif

#define RSSI_CONFIG_FILE "config/rssi.conf"
#define RSSI_DATA_FILE "position_data.csv"
#define RSSI_INVALID (-999)

/* 加载 config/rssi.conf（DB 与 SNMP 解耦）：
 * - 配置了数据库连接即接入 position_data_store 做双向同步；
 * - 配置了 SNMP 且 enabled=1 时开启到位异步信号采集；
 * - 配置缺失或离线时自动回退本地 position_data.csv，失败不影响车辆作业。 */
int RssiStart(void);

/* 正常任务停车到位后提交完整坐标。只保留最新请求，不执行网络或磁盘操作。 */
void RssiRequestSample(unsigned int x, unsigned int y, unsigned int z);

/* 在新的行走命令或坐标修改前调用，取消尚未完成的采样。 */
void RssiCancelSample(void);

/* 取消采样，等待后台退出。 */
void RssiClose(void);

#ifdef __cplusplus
}
#endif
#endif
