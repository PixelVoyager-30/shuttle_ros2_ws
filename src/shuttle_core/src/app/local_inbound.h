/**
 * @file local_inbound.h
 * @brief 本地表单出入库业务编排接口
 */

#ifndef LOCAL_INBOUND_H
#define LOCAL_INBOUND_H

#ifdef __cplusplus
extern "C" {
#endif

#define LOCAL_SKU_DEFAULT_FILE "sku_data.csv"
#define LOCAL_BUSINESS_TASK_DEFAULT_FILE "task_data.csv"

/* 快速检查 sku_file 是否存在且包含待处理/异常记录（不阻塞、不刷错误日志）。
 * 返回 1 表示需要进入业务处理（有待办、执行中、已分配或失败需阻断记录），
 * 返回 0 表示文件不存在或仅有空表/已存储稳态记录，可静默休眠待命。 */
int LocalInbound_HasPendingWork(const char* sku_file);

/* 处理当前 SKU 表内的出入库记录；兼容原离线单元测试契约。 */
int LocalInbound_RunPendingOnce(const char* sku_file,
                                const char* task_file,
                                const char* map_file);

#ifdef __cplusplus
}
#endif

#endif
