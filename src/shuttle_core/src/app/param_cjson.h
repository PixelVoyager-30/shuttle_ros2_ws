/**
 * @file param_cjson.h
 * @brief 基于 cJSON 库的参数配置管理模块
 * @details
 * 本模块使用 cJSON 库实现以下功能：
 * - 从 JSON 配置文件加载参数到 FlashInfo 结构体
 * - 将 FlashInfo 结构体保存到 JSON 配置文件
 * - 单个参数的读写操作
 *
 * 与 Parameter_Set.c 的区别：
 * - Parameter_Set.c 使用简单字符串解析（不依赖外部库）
 * - 本模块使用 cJSON 库进行标准 JSON 解析，更健壮、更灵活
 */

#ifndef PARAM_CJSON_H
#define PARAM_CJSON_H

#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <string.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <errno.h>
#include <limits.h>
#include "cJSON.h"
#include "../common/typestr.h"
#include "../common/log.h"

#define CJSON_CONFIG_FILE_PATH "config/config.json"

/**
 * @brief 使用 cJSON 从配置文件加载所有参数到 FlashInfo
 * @param path 配置文件路径，为 NULL 时使用默认路径
 * @return 0 表示成功，负值表示失败
 */
int cjson_load_config(const char *path);

/**
 * @brief 使用 cJSON 将 FlashInfo 保存到配置文件
 * @param path 配置文件路径，为 NULL 时使用默认路径
 * @return 0 表示成功，负值表示失败
 */
int cjson_save_config(const char *path);

/**
 * @brief 使用 cJSON 从 JSON 文件读取单个参数并赋值到 FlashInfo
 * @param file JSON 文件路径
 * @param param_name 参数名（如 "board_id"、"run_a1" 等）
 * @return 0 成功，-1 参数名不存在，-2 文件读取失败
 */
int cjson_read_param(const char *file, const char *param_name);

/**
 * @brief 使用 cJSON 修改 JSON 文件中的单个参数值
 * @param file JSON 文件路径
 * @param param_name 参数名（如 "board_id"、"run_a1" 等）
 * @param value 要写入的数值
 * @return 0 成功，-1 参数名不存在，-2 文件读取失败，-3 文件写入失败
 */
int cjson_write_param(const char *file, const char *param_name, double value);

#endif /* PARAM_CJSON_H */
