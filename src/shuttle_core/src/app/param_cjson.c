/**
 * @file param_cjson.c
 * @brief 基于 cJSON 库的参数配置管理实现
 * @details
 * 使用 cJSON 标准库实现：
 * 1. 解析配置文件的 JSON 数据放入 FlashInfo 结构体中对应字段
 * 2. 设置参数，可修改配置文件中的数据
 *
 * 与 Parameter_Set.c 的区别：
 * - 使用 cJSON_Parse/cJSON_Print 代替手动字符串解析
 * - 更规范的 JSON 处理，支持任意格式的 JSON 文件
 * - 自动处理 JSON 格式化与缩进
 */

#include "param_cjson.h"
#include <stddef.h>   /* offsetof */

/* ============================================================================
 * 字段类型定义
 * ============================================================================ */
typedef enum {
    CJ_TYPE_INT,         /* int 类型 */
    CJ_TYPE_FLOAT,       /* float 类型 */
    CJ_TYPE_SHORT,       /* unsigned short 类型 */
    CJ_TYPE_CHAR_ARRAY,  /* unsigned char 数组类型 */
} CjsonType;

/* ============================================================================
 * FlashInfo 字段映射表
 * ============================================================================ */
typedef struct {
    const char *name;       /* JSON 中的键名 */
    CjsonType   type;       /* 字段类型 */
    size_t      offset;     /* 在 strflashinfo 结构体中的偏移量 */
    int         array_size; /* 字符数组的长度（仅 CHAR_ARRAY 有效） */
} CjsonFieldEntry;

/**
 * @brief FlashInfo 结构体所有字段与 JSON 键的映射表
 * @note 使用 offsetof 宏确保结构体字段偏移量始终正确
 */
static const CjsonFieldEntry field_table[] = {
    /* ===== 字符数组参数 ===== */
    { "MakeTime",          CJ_TYPE_CHAR_ARRAY, offsetof(strflashinfo, MakeTime),          14 },
    { "ip_addr",           CJ_TYPE_CHAR_ARRAY, offsetof(strflashinfo, ip_addr),            4 },
    { "TP_sacn_point",     CJ_TYPE_CHAR_ARRAY, offsetof(strflashinfo, TP_sacn_point),      4 },
    { "ip_wifi",           CJ_TYPE_CHAR_ARRAY, offsetof(strflashinfo, ip_wifi),            4 },
    { "remoteip",          CJ_TYPE_CHAR_ARRAY, offsetof(strflashinfo, remoteip),           4 },

    /* ===== short 参数 ===== */
    { "board_id",          CJ_TYPE_SHORT,       offsetof(strflashinfo, board_id),          0 },
    { "ip_port",           CJ_TYPE_SHORT,       offsetof(strflashinfo, ip_port),           0 },
    { "TCP_UDP_type",      CJ_TYPE_SHORT,       offsetof(strflashinfo, TCP_UDP_type),      0 },
    { "ZCollision_mode",   CJ_TYPE_SHORT,       offsetof(strflashinfo, ZCollision_mode),   0 },
    { "HCollision_mode",   CJ_TYPE_SHORT,       offsetof(strflashinfo, HCollision_mode),   0 },
    { "ZCorrection_mode",  CJ_TYPE_SHORT,       offsetof(strflashinfo, ZCorrection_mode),  0 },
    { "HCorrection_mode",  CJ_TYPE_SHORT,       offsetof(strflashinfo, HCorrection_mode),  0 },
    { "factorytest_mode",  CJ_TYPE_SHORT,       offsetof(strflashinfo, factorytest_mode),  0 },
    { "udp_demo_port",     CJ_TYPE_SHORT,       offsetof(strflashinfo, udp_demo_port),     0 },
    { "udp_rev_port",      CJ_TYPE_SHORT,       offsetof(strflashinfo, udp_rev_port),      0 },

    /* ===== int 参数（unsigned long） ===== */
    { "flex_num",          CJ_TYPE_INT,         offsetof(strflashinfo, flex_num),          0 },
    { "runH_down",         CJ_TYPE_INT,         offsetof(strflashinfo, runH_down),         0 },
    { "runZ_down",         CJ_TYPE_INT,         offsetof(strflashinfo, runZ_down),         0 },
    { "runZ_keep",         CJ_TYPE_INT,         offsetof(strflashinfo, runZ_keep),         0 },
    { "runH_keep",         CJ_TYPE_INT,         offsetof(strflashinfo, runH_keep),         0 },
    { "shukong_mode",      CJ_TYPE_INT,         offsetof(strflashinfo, close_hole_location),0 },

    /* ===== float 参数 ===== */
    { "speedS",            CJ_TYPE_FLOAT,       offsetof(strflashinfo, speedS),            0 },
    { "Mileage",           CJ_TYPE_FLOAT,       offsetof(strflashinfo, Mileage),           0 },
    { "HMileage",          CJ_TYPE_FLOAT,       offsetof(strflashinfo, HMileage),          0 },
    { "flex_s_omore",      CJ_TYPE_FLOAT,       offsetof(strflashinfo, flex_s_omore),      0 },
    { "flex_SD",           CJ_TYPE_FLOAT,       offsetof(strflashinfo, flex_SD),           0 },
    { "flex_DD",           CJ_TYPE_FLOAT,       offsetof(strflashinfo, flex_DD),           0 },
    { "flex_Up_DD",        CJ_TYPE_FLOAT,       offsetof(strflashinfo, flex_Up_DD),        0 },
    { "run_Vmax",          CJ_TYPE_FLOAT,       offsetof(strflashinfo, run_Vmax),          0 },
    { "run_aa",            CJ_TYPE_FLOAT,       offsetof(strflashinfo, run_aa),            0 },
    { "run_a1",            CJ_TYPE_FLOAT,       offsetof(strflashinfo, run_a1),            0 },
    { "run_a2",            CJ_TYPE_FLOAT,       offsetof(strflashinfo, run_a2),            0 },
    { "runH_Vmax",         CJ_TYPE_FLOAT,       offsetof(strflashinfo, runH_Vmax),         0 },
    { "runH_aa",           CJ_TYPE_FLOAT,       offsetof(strflashinfo, runH_aa),           0 },
    { "runH_a1",           CJ_TYPE_FLOAT,       offsetof(strflashinfo, runH_a1),           0 },
    { "runH_a2",           CJ_TYPE_FLOAT,       offsetof(strflashinfo, runH_a2),           0 },
    { "runZ_mix_adc",      CJ_TYPE_FLOAT,       offsetof(strflashinfo, runZ_mix_adc),      0 },
    { "runH_mix_adc",      CJ_TYPE_FLOAT,       offsetof(strflashinfo, runH_mix_adc),      0 },
    { "runZ_s",            CJ_TYPE_FLOAT,       offsetof(strflashinfo, runZ_s),            0 },
    { "runH_s",            CJ_TYPE_FLOAT,       offsetof(strflashinfo, runH_s),            0 },
    { "runZ_k",            CJ_TYPE_FLOAT,       offsetof(strflashinfo, runZ_k),            0 },
    { "runH_k",            CJ_TYPE_FLOAT,       offsetof(strflashinfo, runH_k),            0 },
    { "runZ_s0",           CJ_TYPE_FLOAT,       offsetof(strflashinfo, runZ_s0),           0 },
    { "runH_s0",           CJ_TYPE_FLOAT,       offsetof(strflashinfo, runH_s0),           0 },
    { "DvalueS",           CJ_TYPE_FLOAT,       offsetof(strflashinfo, DvalueS),           0 },
    { "DvalueC",           CJ_TYPE_FLOAT,       offsetof(strflashinfo, DvalueC),           0 },
    { "jiaozheng",         CJ_TYPE_FLOAT,       offsetof(strflashinfo, jiaozheng),         0 },
    { "pos_k",             CJ_TYPE_FLOAT,       offsetof(strflashinfo, pos_k),             0 },
    { "pos_k_H",           CJ_TYPE_FLOAT,       offsetof(strflashinfo, pos_k_H),           0 },
    { "speedC",            CJ_TYPE_FLOAT,       offsetof(strflashinfo, speedC),            0 },
    { "flex_SD_put",       CJ_TYPE_FLOAT,       offsetof(strflashinfo, flex_SD_put),       0 },
    { "flex_Up_put",       CJ_TYPE_FLOAT,       offsetof(strflashinfo, flex_Up_put),       0 },

    { NULL, 0, 0, 0 }  /* 结束标记 */
};

/* ============================================================================
 * 内部辅助函数：通过字段名查找映射表条目
 * ============================================================================ */
static const CjsonFieldEntry *find_field_entry(const char *name)
{
    if (!name) return NULL;
    for (int i = 0; field_table[i].name != NULL; i++) {
        if (strcmp(field_table[i].name, name) == 0) {
            return &field_table[i];
        }
    }
    return NULL;
}

/* ============================================================================
 * 内部辅助函数：从 cJSON 对象中读取指定字段的值，写入 FlashInfo
 * ============================================================================ */

/**
 * @brief 将 cJSON 数值写入 FlashInfo 对应字段
 */
static void set_field_from_cjson(const CjsonFieldEntry *entry, cJSON *item)
{
    if (!entry || !item) return;

    unsigned char *base = (unsigned char *)&FlashInfo;
    void *field_ptr = base + entry->offset;

    switch (entry->type) {
    case CJ_TYPE_INT:
        if (cJSON_IsNumber(item)) {
            *((unsigned long *)field_ptr) = (unsigned long)item->valuedouble;
        }
        break;

    case CJ_TYPE_SHORT:
        if (cJSON_IsNumber(item)) {
            *((unsigned short *)field_ptr) = (unsigned short)item->valuedouble;
        }
        break;

    case CJ_TYPE_FLOAT:
        if (cJSON_IsNumber(item)) {
            *((float *)field_ptr) = (float)item->valuedouble;
        }
        break;

    case CJ_TYPE_CHAR_ARRAY:
        if (cJSON_IsArray(item)) {
            int count = cJSON_GetArraySize(item);
            if (count > entry->array_size)
                count = entry->array_size;

            unsigned char *arr = (unsigned char *)field_ptr;
            for (int i = 0; i < count; i++) {
                cJSON *elem = cJSON_GetArrayItem(item, i);
                if (cJSON_IsNumber(elem)) {
                    arr[i] = (unsigned char)elem->valuedouble;
                }
            }
        }
        break;
    }
}

/* ============================================================================
 * 内部辅助函数：将 FlashInfo 字段的值添加到 cJSON 对象中
 * ============================================================================ */

/**
 * @brief 将 FlashInfo 指定字段添加为 cJSON 对象的属性
 */
static void add_field_to_cjson(cJSON *obj, const CjsonFieldEntry *entry)
{
    if (!obj || !entry) return;

    unsigned char *base = (unsigned char *)&FlashInfo;
    void *field_ptr = base + entry->offset;

    switch (entry->type) {
    case CJ_TYPE_INT:
        cJSON_AddNumberToObject(obj, entry->name,
                                (double)(*((unsigned long *)field_ptr)));
        break;

    case CJ_TYPE_SHORT:
        cJSON_AddNumberToObject(obj, entry->name,
                                (double)(*((unsigned short *)field_ptr)));
        break;

    case CJ_TYPE_FLOAT:
        cJSON_AddNumberToObject(obj, entry->name,
                                (double)(*((float *)field_ptr)));
        break;

    case CJ_TYPE_CHAR_ARRAY: {
        cJSON *arr = cJSON_CreateArray();
        if (!arr) break;
        unsigned char *src = (unsigned char *)field_ptr;
        for (int i = 0; i < entry->array_size; i++) {
            cJSON_AddItemToArray(arr, cJSON_CreateNumber(src[i]));
        }
        cJSON_AddItemToObject(obj, entry->name, arr);
        break;
    }
    }
}

/* ============================================================================
 * 内部辅助函数：读取整个 JSON 文件内容到字符串
 * ============================================================================ */

/**
 * @brief 读取文件全部内容到动态分配的字符串中
 * @param path 文件路径
 * @param out_str 输出的字符串指针（调用者负责 free）
 * @return 读取的字节数，负值表示失败
 */
static long read_file_to_string(const char *path, char **out_str)
{
    *out_str = NULL;

    FILE *f = fopen(path, "rb");
    if (!f) {
        LOG_ERROR("param_cjson: 无法打开文件: %s\n", path);
        return -1;
    }

    if (fseek(f, 0, SEEK_END) != 0) { fclose(f); return -2; }
    long sz = ftell(f);
    if (sz <= 0) { fclose(f); return -3; }
    if (fseek(f, 0, SEEK_SET) != 0) { fclose(f); return -4; }

    char *buf = (char *)malloc(sz + 1);
    if (!buf) { fclose(f); return -5; }

    size_t readn = fread(buf, 1, sz, f);
    fclose(f);
    buf[readn] = '\0';
    *out_str = buf;

    LOG_INFO("param_cjson: 从 %s 读取 %zu 字节\n", path, readn);
    return (long)readn;
}

/* ============================================================================
 * 对外接口：使用 cJSON 从配置文件加载所有参数到 FlashInfo
 * ============================================================================ */

/**
 * @brief 使用 cJSON 从配置文件加载所有参数到 FlashInfo
 * @param path 配置文件路径，为 NULL 时使用默认路径
 * @return 0 表示成功，负值表示失败
 */
int cjson_load_config(const char *path)
{
    const char *config_path = path ? path : CJSON_CONFIG_FILE_PATH;

    /* 读取 JSON 文件内容 */
    char *json_str = NULL;
    long readn = read_file_to_string(config_path, &json_str);
    if (readn < 0 || !json_str) {
        return -1;
    }

    /* 使用 cJSON 解析 */
    cJSON *root = cJSON_Parse(json_str);
    free(json_str);

    if (!root) {
        const char *err = cJSON_GetErrorPtr();
        LOG_ERROR("param_cjson: JSON 解析失败: %s\n",
                  err ? err : "未知错误");
        return -2;
    }

    if (!cJSON_IsObject(root)) {
        LOG_ERROR("param_cjson: JSON 根节点不是对象\n");
        cJSON_Delete(root);
        return -3;
    }

    /* 遍历映射表，从 JSON 中读取每个字段并写入 FlashInfo */
    int loaded_count = 0;
    for (int i = 0; field_table[i].name != NULL; i++) {
        const CjsonFieldEntry *entry = &field_table[i];
        cJSON *item = cJSON_GetObjectItem(root, entry->name);
        if (item) {
            set_field_from_cjson(entry, item);
            loaded_count++;
        }
    }

    LOG_INFO("param_cjson: 成功从 JSON 加载 %d 个字段到 FlashInfo\n",
             loaded_count);

    cJSON_Delete(root);
    return 0;
}

/* ============================================================================
 * 对外接口：使用 cJSON 将 FlashInfo 保存到配置文件
 * ============================================================================ */

/**
 * @brief 使用 cJSON 将 FlashInfo 保存到配置文件（原子写入）
 * @param path 配置文件路径，为 NULL 时使用默认路径
 * @return 0 表示成功，负值表示失败
 */
int cjson_save_config(const char *path)
{
    const char *config_path = path ? path : CJSON_CONFIG_FILE_PATH;

    /* 创建 JSON 对象 */
    cJSON *root = cJSON_CreateObject();
    if (!root) {
        LOG_ERROR("param_cjson: 创建 JSON 对象失败\n");
        return -1;
    }

    /* 遍历映射表，将 FlashInfo 的每个字段添加到 JSON 对象 */
    for (int i = 0; field_table[i].name != NULL; i++) {
        add_field_to_cjson(root, &field_table[i]);
    }

    /* 序列化 JSON 为格式化的字符串 */
    char *json_str = cJSON_Print(root);
    cJSON_Delete(root);

    if (!json_str) {
        LOG_ERROR("param_cjson: JSON 序列化失败\n");
        return -2;
    }

    /* 原子写入：先写临时文件，再 rename */
    char tmp_path[PATH_MAX];
    snprintf(tmp_path, sizeof(tmp_path), "%s.tmp", config_path);

    FILE *fp = fopen(tmp_path, "w");
    if (!fp) {
        LOG_ERROR("param_cjson: 无法创建临时文件: %s\n", tmp_path);
        free(json_str);
        return -3;
    }

    size_t len = strlen(json_str);
    if (fwrite(json_str, 1, len, fp) != len) {
        LOG_ERROR("param_cjson: 写入临时文件失败\n");
        fclose(fp);
        unlink(tmp_path);
        free(json_str);
        return -4;
    }

    fclose(fp);
    free(json_str);

    /* 原子替换目标文件 */
    if (rename(tmp_path, config_path) != 0) {
        LOG_ERROR("param_cjson: rename 失败: %s -> %s\n", tmp_path, config_path);
        unlink(tmp_path);
        return -5;
    }

    LOG_INFO("param_cjson: 已保存配置到 %s\n", config_path);
    return 0;
}

/* ============================================================================
 * 对外接口：使用 cJSON 读取单个参数并赋值到 FlashInfo
 * ============================================================================ */

/**
 * @brief 使用 cJSON 从 JSON 文件读取单个参数并赋值到 FlashInfo
 * @param file JSON 文件路径
 * @param param_name 参数名（如 "board_id"、"run_a1" 等）
 * @return 0 成功，-1 参数名不存在，-2 文件读取失败
 */
int cjson_read_param(const char *file, const char *param_name)
{
    if (!file || !param_name) {
        LOG_ERROR("param_cjson: read_param 参数为空\n");
        return -1;
    }

    /* 查找参数在映射表中的位置 */
    const CjsonFieldEntry *entry = find_field_entry(param_name);
    if (!entry) {
        LOG_WARN("param_cjson: 参数名 '%s' 不存在于映射表中\n", param_name);
        return -1;
    }

    /* 读取并解析 JSON 文件 */
    char *json_str = NULL;
    long readn = read_file_to_string(file, &json_str);
    if (readn < 0 || !json_str) {
        return -2;
    }

    cJSON *root = cJSON_Parse(json_str);
    free(json_str);

    if (!root) {
        LOG_ERROR("param_cjson: JSON 解析失败\n");
        return -2;
    }

    /* 查找并读取指定参数 */
    cJSON *item = cJSON_GetObjectItem(root, param_name);
    if (!item) {
        LOG_WARN("param_cjson: 在 JSON 中未找到参数 '%s'\n", param_name);
        cJSON_Delete(root);
        return -2;
    }

    /* 写入 FlashInfo */
    set_field_from_cjson(entry, item);

    LOG_INFO("param_cjson: 已读取 %s 并赋值到 FlashInfo\n", param_name);

    cJSON_Delete(root);
    return 0;
}

/* ============================================================================
 * 对外接口：使用 cJSON 修改 JSON 文件中的单个参数值
 * ============================================================================ */

/**
 * @brief 使用 cJSON 修改 JSON 文件中的单个参数值（同时更新 FlashInfo）
 * @param file JSON 文件路径
 * @param param_name 参数名（如 "board_id"、"run_a1" 等）
 * @param value 要写入的数值（对数组类型，作为整数写入 [byte0,byte1,byte2,byte3]）
 * @return 0 成功，-1 参数名不存在，-2 文件读取失败，-3 文件写入失败
 */
int cjson_write_param(const char *file, const char *param_name, double value)
{
    if (!file || !param_name) {
        LOG_ERROR("param_cjson: write_param 参数为空\n");
        return -1;
    }

    /* 查找参数在映射表中的位置 */
    const CjsonFieldEntry *entry = find_field_entry(param_name);
    if (!entry) {
        LOG_WARN("param_cjson: 参数名 '%s' 不存在于映射表中\n", param_name);
        return -1;
    }

    /* 读取并解析 JSON 文件 */
    char *json_str = NULL;
    long readn = read_file_to_string(file, &json_str);
    if (readn < 0 || !json_str) {
        return -2;
    }

    cJSON *root = cJSON_Parse(json_str);
    free(json_str);

    if (!root) {
        LOG_ERROR("param_cjson: JSON 解析失败\n");
        return -2;
    }

    /* 查找或创建该参数项 */
    cJSON *item = cJSON_GetObjectItem(root, param_name);
    if (item) {
        /* 替换已有项：先删除旧值，再添加新值 */
        cJSON *new_item = NULL;

        switch (entry->type) {
        case CJ_TYPE_INT:
        case CJ_TYPE_SHORT:
            new_item = cJSON_CreateNumber((double)((int)value));
            break;

        case CJ_TYPE_FLOAT:
            new_item = cJSON_CreateNumber(value);
            break;

        case CJ_TYPE_CHAR_ARRAY: {
            /* 数组类型：将 int value 解析为 [byte0,byte1,byte2,byte3] */
            unsigned int ip_val = (unsigned int)value;
            cJSON *arr = cJSON_CreateArray();
            if (arr) {
                cJSON_AddItemToArray(arr,
                    cJSON_CreateNumber((double)((ip_val >> 24) & 0xFF)));
                cJSON_AddItemToArray(arr,
                    cJSON_CreateNumber((double)((ip_val >> 16) & 0xFF)));
                cJSON_AddItemToArray(arr,
                    cJSON_CreateNumber((double)((ip_val >> 8) & 0xFF)));
                cJSON_AddItemToArray(arr,
                    cJSON_CreateNumber((double)(ip_val & 0xFF)));
            }
            new_item = arr;
            break;
        }
        }

        if (new_item) {
            cJSON_ReplaceItemInObject(root, param_name, new_item);
        }
    } else {
        /* 键不存在时添加 */
        switch (entry->type) {
        case CJ_TYPE_INT:
        case CJ_TYPE_SHORT:
            cJSON_AddNumberToObject(root, param_name, (double)((int)value));
            break;

        case CJ_TYPE_FLOAT:
            cJSON_AddNumberToObject(root, param_name, value);
            break;

        case CJ_TYPE_CHAR_ARRAY: {
            unsigned int ip_val = (unsigned int)value;
            cJSON *arr = cJSON_CreateArray();
            if (arr) {
                cJSON_AddItemToArray(arr,
                    cJSON_CreateNumber((double)((ip_val >> 24) & 0xFF)));
                cJSON_AddItemToArray(arr,
                    cJSON_CreateNumber((double)((ip_val >> 16) & 0xFF)));
                cJSON_AddItemToArray(arr,
                    cJSON_CreateNumber((double)((ip_val >> 8) & 0xFF)));
                cJSON_AddItemToArray(arr,
                    cJSON_CreateNumber((double)(ip_val & 0xFF)));
                cJSON_AddItemToObject(root, param_name, arr);
            }
            break;
        }
        }
    }

    /* 同时更新 FlashInfo 中的值 */
    cJSON *updated_item = cJSON_GetObjectItem(root, param_name);
    if (updated_item) {
        set_field_from_cjson(entry, updated_item);
    }

    /* 序列化并写入文件 */
    char *new_json_str = cJSON_Print(root);
    cJSON_Delete(root);

    if (!new_json_str) {
        LOG_ERROR("param_cjson: JSON 序列化失败\n");
        return -3;
    }

    /* 原子写入 */
    char tmp_path[PATH_MAX];
    snprintf(tmp_path, sizeof(tmp_path), "%s.tmp", file);

    FILE *fp = fopen(tmp_path, "w");
    if (!fp) {
        LOG_ERROR("param_cjson: 无法创建临时文件\n");
        free(new_json_str);
        return -3;
    }

    size_t len = strlen(new_json_str);
    if (fwrite(new_json_str, 1, len, fp) != len) {
        LOG_ERROR("param_cjson: 写入临时文件失败\n");
        fclose(fp);
        unlink(tmp_path);
        free(new_json_str);
        return -3;
    }

    fclose(fp);
    free(new_json_str);

    if (rename(tmp_path, file) != 0) {
        LOG_ERROR("param_cjson: rename 失败\n");
        unlink(tmp_path);
        return -3;
    }

    LOG_INFO("param_cjson: 已修改 %s = %f 并保存到 %s\n",
             param_name, value, file);
    return 0;
}
