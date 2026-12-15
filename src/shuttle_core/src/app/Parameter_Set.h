/**
 * @file Parameter_Set.h
 * @brief 参数配置管理模块
 * @details
 * 本模块提供以下功能：
 * - 从JSON配置文件加载参数到FlashInfo
 * - 将FlashInfo保存到JSON配置文件
 * - 支持简单的JSON解析（不依赖cJSON库）
 * - 预留cJSON库接口以供未来扩展
 *
 * 设计说明：
 * - 使用原子写入方式确保配置文件一致性
 * - 支持部分参数加载，未找到的参数保持默认值
 * - 提供静态函数供模块内部使用，公开函数供外部调用
 */

#ifndef PARAMETER_SET_H
#define PARAMETER_SET_H

#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <pthread.h>
#include <string.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <libgen.h>
#include <limits.h>
#include <errno.h>
#include "../common/typestr.h"
#include "../driver/web/web_data.h"
#include "../app/web_control.h"
#include "../driver/network/tcp_server.h"
#include "../driver/network/tcp_client.h"

#define CONFIG_FILE_PATH "config/config.json"

/**
 * @brief 保存当前FlashInfo到配置文件（对外接口）
 * @return 0表示成功，负值表示失败
 */
int save_current_config(void);

/**
 * @brief 检查是否有参数发生了变更
 * @return 1表示有变更，0表示无变更
 */
int param_has_changes(void);

/**
 * @brief 清除所有参数的变更标志
 */
void param_clear_changes(void);

/**
 * @brief 监测参数变化并返回改变的参数下标
 * @details 该函数在主函数中轮询调用，用于监测是否有参数改变
 * @return >=0表示发生改变的参数在param_table中的下标，-1表示无参数改变
 */
int param_check_changes(void);

// ============================================================================
// 单个参数读写接口
// ============================================================================

/**
 * @brief 参数类型枚举
 */
typedef enum {
    PARAM_TYPE_INT,      // 整数类型
    PARAM_TYPE_FLOAT,    // 浮点类型
    PARAM_TYPE_SHORT,    // 短整数类型
    PARAM_TYPE_CHAR_ARRAY // 字符数组类型
} ParamType;

/**
 * @brief 读取单个整型参数
 * @param param_name 参数名（如"flex_SD"、"board_id"等）
 * @param out_value 输出的参数值
 * @return 0表示成功，-1表示参数名不存在
 */
int param_get_int(const char *param_name, int *out_value);

/**
 * @brief 设置单个整型参数
 * @param param_name 参数名（如"flex_SD"、"board_id"等）
 * @param value 要设置的值
 * @return 0表示成功，-1表示参数名不存在
 */
int param_set_int(const char *param_name, int value);

/**
 * @brief 读取单个浮点型参数
 * @param param_name 参数名（如"runZ_mix_adc"、"runH_a1"等）
 * @param out_value 输出的参数值
 * @return 0表示成功，-1表示参数名不存在
 */
int param_get_float(const char *param_name, float *out_value);

/**
 * @brief 设置单个浮点型参数
 * @param param_name 参数名（如"runZ_mix_adc"、"runH_a1"等）
 * @param value 要设置的值
 * @return 0表示成功，-1表示参数名不存在
 */
int param_set_float(const char *param_name, float value);

/**
 * @brief 读取单个短整型参数
 * @param param_name 参数名（如"ip_port"、"flexTalarm"等）
 * @param out_value 输出的参数值
 * @return 0表示成功，-1表示参数名不存在
 */
int param_get_short(const char *param_name, short *out_value);

/**
 * @brief 设置单个短整型参数
 * @param param_name 参数名（如"ip_port"、"flexTalarm"等）
 * @param value 要设置的值
 * @return 0表示成功，-1表示参数名不存在
 */
int param_set_short(const char *param_name, short value);

/**
 * @brief 从配置文件加载参数到FlashInfo（对外接口）
 * @param config_path 配置文件路径，为NULL时使用默认路径
 * @return 0表示成功，负值表示失败
 */
int load_config_file(const char *config_path);

/**
 * @brief 参数读写接口测试函数
 * @details 测试单个参数读写接口的基本功能
 * 使用方法: 在main函数或其他地方调用 test_param_interface();
 */
void test_param_interface(void);

// ============================================================================
// 便捷JSON读写函数
// ============================================================================

/**
 * @brief 从JSON文件读取参数，赋值给FlashInfo
 * @param file JSON文件路径
 * @param param_name 参数名（如"board_id"、"run_a1"等）
 * @return 0成功，-1参数名不存在，-2文件读取失败
 *
 * @details 该函数从指定的JSON文件中读取指定参数的值，
 *          并赋值给FlashInfo结构体中对应的成员
 *
 * 示例:
 *   // 从config.json读取board_id并赋值给FlashInfo.board_id
 *   Read_Data_From_Json("/home/jack/linux_shuttle/Web/config/config.json", "board_id");
 *
 *   // 从config.json读取run_a1并赋值给FlashInfo.run_a1
 *   Read_Data_From_Json("/home/jack/linux_shuttle/Web/config/config.json", "run_a1");
 */
int Read_Data_From_Json(const char *file, const char *param_name);

/**
 * @brief 修改JSON文件中的参数值
 * @param file JSON文件路径
 * @param param_name 参数名（如"board_id"、"run_a1"等）
 * @param value 要写入的数值（支持整数和浮点数）
 * @return 0成功，-1参数名不存在，-2文件读取失败，-3文件写入失败
 *
 * @details 该函数修改指定JSON文件中指定参数的值，
 *          使用原子写入方式确保数据一致性
 *
 * 示例:
 *   // 修改config.json中的board_id为10
 *   Write_Data_To_Json("/home/jack/linux_shuttle/Web/config/config.json", "board_id", 10);
 *
 *   // 修改config.json中的run_a1为0.5
 *   Write_Data_To_Json("/home/jack/linux_shuttle/Web/config/config.json", "run_a1", 0.5);
 */
int Write_Data_To_Json(const char *file, const char *param_name, double value);

int Load_Config(void);

void Process_FlashInfo_Changes(void);


#endif /* PARAMETER_SET_H */