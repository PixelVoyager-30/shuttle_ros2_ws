#include "Parameter_Set.h"
#include <ctype.h>
#include "../common/log.h"

// 导出宏定义，用于 Python ctypes 调用
#ifdef __GNUC__
#define EXPORT __attribute__((visibility("default")))
#else
#define EXPORT
#endif

/**
 * @brief 参数查找结构体（支持字符数组）
 */
typedef struct {
    const char *name;   // 参数名
    void *ptr;          // 参数指针
    ParamType type;     // 参数类型
    unsigned int changed; // 参数变更标志：1表示已修改，0表示未修改
    int array_size;      // 字符数组大小（仅对PARAM_TYPE_CHAR_ARRAY有效）
} ParamEntry;

/**
 * @brief 参数查找表 - 严格按照strflashinfo结构体顺序
 */
static ParamEntry param_table[] = {
    // 字符数组参数
    // unsigned char MakeTime[14];  // 生产日期
    {"MakeTime", &FlashInfo.MakeTime[0], PARAM_TYPE_CHAR_ARRAY, 0, 14},

    // unsigned short board_id;
    {"board_id", &FlashInfo.board_id, PARAM_TYPE_SHORT, 0, 0},

    // unsigned char ip_addr[4];   // 本机ip
    {"ip_addr", &FlashInfo.ip_addr[0], PARAM_TYPE_CHAR_ARRAY, 0, 4},
    // unsigned char ip_addr[4];   // rfid码设置
    {"TP_sacn_point", &FlashInfo.TP_sacn_point[0], PARAM_TYPE_CHAR_ARRAY, 0, 4},

    // unsigned short ip_port;
    {"ip_port", &FlashInfo.ip_port, PARAM_TYPE_SHORT, 0, 0},

    // unsigned char ip_wifi[4];   // WiFi模块ip
    {"ip_wifi", &FlashInfo.ip_wifi[0], PARAM_TYPE_CHAR_ARRAY, 0, 4},

    // float speedS;                // 直行点动转速
    {"speedS", &FlashInfo.speedS, PARAM_TYPE_FLOAT, 0, 0},

    // float Mileage;               // 直行里程
    {"Mileage", &FlashInfo.Mileage, PARAM_TYPE_FLOAT, 0, 0},

    // float HMileage;              // 横行里程
    {"HMileage", &FlashInfo.HMileage, PARAM_TYPE_FLOAT, 0, 0},

    // unsigned long flex_num;      // 伸缩叉使用次数
    {"flex_num", &FlashInfo.flex_num, PARAM_TYPE_INT, 0, 0},

    // float flex_s_omore;           // 回拉距离
    {"flex_s_omore", &FlashInfo.flex_s_omore, PARAM_TYPE_FLOAT, 0, 0},

    // float flex_SD;               // 单伸距离 - 切直行电机旋转圈数
    {"flex_SD", &FlashInfo.flex_SD, PARAM_TYPE_FLOAT, 0, 0},

    // float flex_DD;               // 双伸距离 - 切横行电机旋转圈数
    {"flex_DD", &FlashInfo.flex_DD, PARAM_TYPE_FLOAT, 0, 0},

    // float flex_Up_DD;            // 提升机取货距离 --- 提升机检测
    {"flex_Up_DD", &FlashInfo.flex_Up_DD, PARAM_TYPE_FLOAT, 0, 0},

    // float run_Vmax;             // 直行最大速度
    {"run_Vmax", &FlashInfo.run_Vmax, PARAM_TYPE_FLOAT, 0, 0},

    // float run_aa;               // 直行加加速度
    {"run_aa", &FlashInfo.run_aa, PARAM_TYPE_FLOAT, 0, 0},

    // float run_a1;               // 直行加速度
    {"run_a1", &FlashInfo.run_a1, PARAM_TYPE_FLOAT, 0, 0},

    // float run_a2;               // 直行减速
    {"run_a2", &FlashInfo.run_a2, PARAM_TYPE_FLOAT, 0, 0},

    // float runH_Vmax;            // 横行最大速度
    {"runH_Vmax", &FlashInfo.runH_Vmax, PARAM_TYPE_FLOAT, 0, 0},

    // float runH_aa;              // 横行加加速度
    {"runH_aa", &FlashInfo.runH_aa, PARAM_TYPE_FLOAT, 0, 0},

    // float runH_a1;              // 横行加速度
    {"runH_a1", &FlashInfo.runH_a1, PARAM_TYPE_FLOAT, 0, 0},

    // float runH_a2;              // 横行减速度
    {"runH_a2", &FlashInfo.runH_a2, PARAM_TYPE_FLOAT, 0, 0},

    // unsigned long runH_down;    // 横行降沿
    {"runH_down", &FlashInfo.runH_down, PARAM_TYPE_INT, 0, 0},

    // unsigned long runZ_down;    // 直行降沿
    {"runZ_down", &FlashInfo.runZ_down, PARAM_TYPE_INT, 0, 0},

    // unsigned long runZ_keep;    // 直行保持
    {"runZ_keep", &FlashInfo.runZ_keep, PARAM_TYPE_INT, 0, 0},

    // unsigned long runH_keep;    // 横行保持
    {"runH_keep", &FlashInfo.runH_keep, PARAM_TYPE_INT, 0, 0},

    // float runZ_mix_adc;         // 直行定位速度
    {"runZ_mix_adc", &FlashInfo.runZ_mix_adc, PARAM_TYPE_FLOAT, 0, 0},

    // float runH_mix_adc;         // 横行定位速度
    {"runH_mix_adc", &FlashInfo.runH_mix_adc, PARAM_TYPE_FLOAT, 0, 0},

    // float runZ_s;               // 直行二段速距离 --- 顶升电机找原点时的转速
    {"runZ_s", &FlashInfo.runZ_s, PARAM_TYPE_FLOAT, 0, 0},

    // float runH_s;               // 横行二段速距离 --- 顶升电机最大转速
    {"runH_s", &FlashInfo.runH_s, PARAM_TYPE_FLOAT, 0, 0},

    // float runZ_k;               // 直行脉冲修正系数
    {"runZ_k", &FlashInfo.runZ_k, PARAM_TYPE_FLOAT, 0, 0},

    // float runH_k;               // 横行脉冲修正系数
    {"runH_k", &FlashInfo.runH_k, PARAM_TYPE_FLOAT, 0, 0},

    // float runZ_s0;              // 直行提前减速距离 --- 提前减速位移
    {"runZ_s0", &FlashInfo.runZ_s0, PARAM_TYPE_FLOAT, 0, 0},

    // float runH_s0;              // 横行提前减速距离 --- 提前减速位移
    {"runH_s0", &FlashInfo.runH_s0, PARAM_TYPE_FLOAT, 0, 0},

    // float DvalueS;             // 直行位移容差值
    {"DvalueS", &FlashInfo.DvalueS, PARAM_TYPE_FLOAT, 0, 0},

    // float DvalueC;             // 横行位移容差值
    {"DvalueC", &FlashInfo.DvalueC, PARAM_TYPE_FLOAT, 0, 0},

    // float jiaozheng;           // RFID扫码矫正
    {"jiaozheng", &FlashInfo.jiaozheng, PARAM_TYPE_FLOAT, 0, 0},

    // float pos_k;               // 直行编码器修正系数
    {"pos_k", &FlashInfo.pos_k, PARAM_TYPE_FLOAT, 0, 0},

    // float pos_k_H;             // 横行编码器修正系数
    {"pos_k_H", &FlashInfo.pos_k_H, PARAM_TYPE_FLOAT, 0, 0},

    // float speedC;              // 横行点动转速
    {"speedC", &FlashInfo.speedC, PARAM_TYPE_FLOAT, 0, 0},

    //unsigned char remoteip[4];  //远端服务器地址
    {"remoteip", &FlashInfo.remoteip[0], PARAM_TYPE_CHAR_ARRAY, 0, 4},

    // unsigned short udp_demo_port;      // 定义udp连接的端口 ----主动上传的远端接口
    {"udp_demo_port", &FlashInfo.udp_demo_port, PARAM_TYPE_SHORT, 0, 0},

    // unsigned short udp_rev_port;       // 接收的远端端口号
    {"udp_rev_port", &FlashInfo.udp_rev_port, PARAM_TYPE_SHORT, 0, 0},

    // float flex_SD_put;          // 单伸放距离 --- 举起脉冲数
    {"flex_SD_put", &FlashInfo.flex_SD_put, PARAM_TYPE_FLOAT, 0, 0},

    // float flex_Up_put;         // 提升机放货
    {"flex_Up_put", &FlashInfo.flex_Up_put, PARAM_TYPE_FLOAT, 0, 0},

    // unsigned char TCP_UDP_type; // TCP/UDP模式切换，0：tcp_server  1：udp  2:tcp_client
    {"TCP_UDP_type", &FlashInfo.TCP_UDP_type, PARAM_TYPE_SHORT, 0, 0},

    // unsigned short ZCollision_mode;    // 直行防撞
    {"ZCollision_mode", &FlashInfo.ZCollision_mode, PARAM_TYPE_SHORT, 0, 0},

    // unsigned short HCollision_mode;    // 横行防撞
    {"HCollision_mode", &FlashInfo.HCollision_mode, PARAM_TYPE_SHORT, 0, 0},

    // int close_hole_location;   // 关闭孔定位功能 ，全用定位板定位
    {"shukong_mode", &FlashInfo.close_hole_location, PARAM_TYPE_INT, 0, 0},
    
    //直行矫正
    {"ZCorrection_mode", &FlashInfo.ZCorrection_mode, PARAM_TYPE_SHORT, 0, 0},
     
    //横行矫正
    {"HCorrection_mode", &FlashInfo.HCorrection_mode, PARAM_TYPE_SHORT, 0, 0},
     //工厂测试
    {"factorytest_mode", &FlashInfo.factorytest_mode, PARAM_TYPE_SHORT, 0, 0},

    {NULL, NULL, PARAM_TYPE_INT, 0, 0} // 结束标记
};

// ============================================================================
// JSON解析相关函数（不依赖cJSON库）
// ============================================================================

/**
 * @brief 简单的JSON解析函数：从缓冲区中查找键并解析double数值
 * @param buf JSON缓冲区
 * @param key 要查找的键名
 * @param out 输出的double值
 * @return 0表示成功，-1表示失败
 */
static int parse_double_from_buf(const char *buf, const char *key, double *out)
{
    char *p = strstr(buf, key);
    if (!p) return -1;
    p = strchr(p, ':');
    if (!p) return -1;
    p++; // 跳过 ':'
    // 跳过空白与可选的引号
    while (*p && (*p == ' ' || *p == '\t' || *p == '\"')) p++;
    char *end = (char*)p;
    // 读取可能的数字（含小数和指数）
    while (*end && (isdigit((unsigned char)*end) || *end == '+' || *end == '-' || *end == '.' || *end == 'e' || *end == 'E')) end++;
    if (end == p) return -1;
    char tmp = *end;
    ((char*)end)[0] = '\0';
    double val = strtod(p, NULL);
    ((char*)end)[0] = tmp;
    *out = val;
    return 0;
}

/**
 * @brief 简单的JSON解析函数：从缓冲区中查找键并解析int数值
 * @param buf JSON缓冲区
 * @param key 要查找的键名
 * @param out 输出的int值
 * @return 0表示成功，-1表示失败
 */
static int parse_int_from_buf(const char *buf, const char *key, int *out)
{
    double d;
    if (parse_double_from_buf(buf, key, &d) == 0) {
        *out = (int)d;
        return 0;
    }
    return -1;
}

/**
 * @brief 简单的JSON解析函数：从缓冲区中查找键并解析字符串数组（格式："[x,y,z]"）
 * @param buf JSON缓冲区
 * @param key 要查找的键名
 * @param out 输出的字符串数组
 * @param max_len 数组最大长度
 * @return 实际读取的长度，-1表示失败
 */
static int parse_string_array_from_buf(const char *buf, const char *key, unsigned char *out, int max_len)
{
    char *p = strstr(buf, key);
    if (!p) return -1;
    p = strchr(p, ':');
    if (!p) return -1;
    p++; // 跳过 ':'

    // 跳过空白和 '['
    while (*p && (*p == ' ' || *p == '\t' || *p == '\n')) p++;
    if (*p == '[') p++;

    int count = 0;
    while (*p && *p != ']' && count < max_len) {
        // 跳过空白
        while (*p && (*p == ' ' || *p == '\t')) p++;
        if (*p == ']' || *p == '\0') break;

        // 读取数字
        int val = 0;
        while (*p && isdigit((unsigned char)*p)) {
            val = val * 10 + (*p - '0');
            p++;
        }
        out[count++] = (unsigned char)val;

        // 跳过空白和逗号
        while (*p && (*p == ' ' || *p == '\t' || *p == ',')) p++;
    }

    return count;
}

/**
 * @brief 从简单的JSON文件读取并应用到FlashInfo（仅覆盖存在的字段）
 * @param path 配置文件路径
 * @return 0表示成功打开并至少检查过文件，负值表示打开或读取失败
 */
static int load_config_and_apply(const char *path)
{
    FILE *f = fopen(path, "rb");
    if (!f) {
        LOG_ERROR("load_config_and_apply: 打开配置文件失败: %s\n", path);
        return -1;
    }

    if (fseek(f, 0, SEEK_END) != 0) { fclose(f); return -2; }
    long sz = ftell(f);
    if (sz <= 0) { fclose(f); return -3; }
    if (fseek(f, 0, SEEK_SET) != 0) { fclose(f); return -4; }

    char *buf = (char*)malloc(sz + 1);
    if (!buf) { fclose(f); return -5; }
    size_t readn = fread(buf, 1, sz, f);
    fclose(f);
    buf[readn] = '\0';

    LOG_INFO("load_config_and_apply: 从 %s 读取 %zu 字节\n", path, readn);

    // 动态遍历参数表，加载所有参数
    int tmpi;
    double tmpd;
    int found_count = 0;

    for (int i = 0; param_table[i].name != NULL; i++) {
        ParamEntry *entry = &param_table[i];

        // 构造 JSON 键名（添加引号）
        char key[128];
        snprintf(key, sizeof(key), "\"%s\"", entry->name);

        switch (entry->type) {
            case PARAM_TYPE_INT:
            case PARAM_TYPE_SHORT:
                if (parse_int_from_buf(buf, key, &tmpi) == 0) {
                    if (entry->type == PARAM_TYPE_INT) {
                        *((int*)entry->ptr) = tmpi;
                    } else {
                        *((short*)entry->ptr) = (short)tmpi;
                    }
                    entry->changed = 0;  // 加载后清除变更标志
                    found_count++;
                }
                break;
            case PARAM_TYPE_FLOAT:
                if (parse_double_from_buf(buf, key, &tmpd) == 0) {
                    *((float*)entry->ptr) = (float)tmpd;
                    entry->changed = 0;  // 加载后清除变更标志
                    found_count++;
                }
                break;
            case PARAM_TYPE_CHAR_ARRAY:
                if (parse_string_array_from_buf(buf, key, (unsigned char*)entry->ptr, entry->array_size) > 0) {
                    entry->changed = 0;  // 加载后清除变更标志
                    found_count++;
                }
                break;
        }
    }

    LOG_INFO("load_config_and_apply: 成功加载 %d 个参数\n", found_count);
    free(buf);
    return 0;
}

/**
 * @brief 将当前FlashInfo写入到指定JSON配置文件（原子替换）
 * @param path 配置文件路径
 * @return 0表示成功，负值表示失败
 */
static int save_config_from_flash(const char *path)
{
    if (!path) return -1;

    char tmp_path[PATH_MAX];
    snprintf(tmp_path, sizeof(tmp_path), "%s.tmp", path);

    // 确保目录存在（mkdir -p）
    char *pathdup = strdup(path);
    if (!pathdup) return -2;
    char *dir = dirname(pathdup);
    if (dir) {
        // 递归创建父目录（简单实现：尝试创建，忽略已存在）
        if (mkdir(dir, 0755) != 0 && errno != EEXIST) {
            // fallback: try system mkdir -p as last resort
            if (mkdir(dir, 0755) != 0 && errno != EEXIST) {
                free(pathdup);
                return -3;
            }
        }
    }
    free(pathdup);

    // 生成 JSON 内容 - 动态遍历参数表
    char buf[4096];  // 增加缓冲区大小以容纳更多参数
    int n = 0;
    int remaining = sizeof(buf);

    // 添加 JSON 开头
    n += snprintf(buf + n, remaining - n, "{\n");

    // 遍历参数表，动态生成 JSON
    for (int i = 0; param_table[i].name != NULL; i++) {
        ParamEntry *entry = &param_table[i];
        const char *comma = (param_table[i + 1].name != NULL) ? "," : "";

        switch (entry->type) {
            case PARAM_TYPE_INT:
                n += snprintf(buf + n, remaining - n,
                    "  \"%s\": %d%s\n",
                    entry->name,
                    *((int*)entry->ptr),
                    comma);
                break;
            case PARAM_TYPE_FLOAT:
                n += snprintf(buf + n, remaining - n,
                    "  \"%s\": %.6f%s\n",
                    entry->name,
                    (double)*((float*)entry->ptr),
                    comma);
                break;
            case PARAM_TYPE_SHORT:
                n += snprintf(buf + n, remaining - n,
                    "  \"%s\": %d%s\n",
                    entry->name,
                    *((short*)entry->ptr),
                    comma);
                break;
            case PARAM_TYPE_CHAR_ARRAY:
                {
                    n += snprintf(buf + n, remaining - n, "  \"%s\": [", entry->name);
                    unsigned char *arr = (unsigned char*)entry->ptr;
                    for (int j = 0; j < entry->array_size; j++) {
                        const char *sep = (j < entry->array_size - 1) ? "," : "";
                        n += snprintf(buf + n, remaining - n, "%d%s", arr[j], sep);
                    }
                    n += snprintf(buf + n, remaining - n, "]%s\n", comma);
                }
                break;
        }

        // 检查缓冲区是否已满
        if (n >= remaining - 100) {
            LOG_ERROR("save_config_from_flash: 缓冲区不足，部分参数可能未保存\n");
            break;
        }
    }

    // 添加 JSON 结尾
    n += snprintf(buf + n, remaining - n, "}\n");

    if (n < 0 || n >= (int)sizeof(buf)) {
        // 输出被截断或错误
        return -4;
    }

    // 写入临时文件，确保持久化，然后原子替换目标文件
    int fd = open(tmp_path, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0) {
        perror("save_config_from_flash: open tmp");
        return -5;
    }
    ssize_t w = write(fd, buf, (size_t)n);
    if (w != n) {
        perror("save_config_from_flash: write");
        close(fd);
        unlink(tmp_path);
        return -6;
    }
    if (fsync(fd) != 0) {
        perror("save_config_from_flash: fsync");
        // 继续尝试替换文件，但记录错误
    }
    close(fd);

    if (rename(tmp_path, path) != 0) {
        perror("save_config_from_flash: rename");
        unlink(tmp_path);
        return -7;
    }

    LOG_INFO("save_config_from_flash: 已保存配置到 %s\n", path);
    return 0;
}

/**
 * @brief 测试：修改 FlashInfo.board_id 并打印，随后尝试保存配置到 CONFIG_FILE_PATH
 * @param new_id 新的board_id值
 */
static void test_change_board_id(int new_id)
{
   LOG_INFO("Test: 修改前 FlashInfo.board_id = %d\n", FlashInfo.board_id);
    FlashInfo.board_id = new_id;
   LOG_INFO("Test: 修改后  FlashInfo.board_id = %d\n", FlashInfo.board_id);

    int rc = save_config_from_flash(CONFIG_FILE_PATH);
    if (rc == 0) {
       LOG_INFO("Test: 已保存配置到 %s\n", CONFIG_FILE_PATH);
    } else {
       LOG_INFO("Test: 保存配置失败 (code=%d)\n", rc);
    }
}

// ============================================================================
// 对外接口函数
// ============================================================================

/**
 * @brief 检查是否有参数发生了变更
 * @return 1表示有变更，0表示无变更
 */
int param_has_changes(void)
{
    for (int i = 0; param_table[i].name != NULL; i++) {
        if (param_table[i].changed) {
            return 1;
        }
    }
    return 0;
}

/**
 * @brief 清除所有参数的变更标志
 */
void param_clear_changes(void)
{
    for (int i = 0; param_table[i].name != NULL; i++) {
        param_table[i].changed = 0;
    }
}

/**
 * @brief 监测参数变化并返回改变的参数下标
 * @details 该函数在主函数中轮询调用，用于监测是否有参数改变
 * @return >=0表示发生改变的参数在param_table中的下标，-1表示无参数改变
 */
int param_check_changes(void)
{
    for (int i = 0; param_table[i].name != NULL; i++) {
        if (param_table[i].changed) {
            return i;
        }
    }

    return -1;
}

/**
 * @brief 保存当前FlashInfo到配置文件（对外接口）
 * @return 0表示成功，负值表示失败
 */
int save_current_config(void)
{
    int ret = save_config_from_flash(CONFIG_FILE_PATH);
    if (ret == 0) {
        // 保存成功后清除所有变更标志
        param_clear_changes();
    }
    return ret;
}

/**
 * @brief 从配置文件加载参数到FlashInfo（对外接口）
 * @param config_path 配置文件路径，为NULL时使用默认路径
 * @return 0表示成功，负值表示失败
 */
int load_config_file(const char *config_path)
{
    const char *path = config_path ? config_path : CONFIG_FILE_PATH;
    return load_config_and_apply(path);
}

// ============================================================================
// 单个参数读写接口实现
// ============================================================================
/**
 * @brief 根据参数名在表中查找参数
 * @param param_name 参数名
 * @return 找到的参数条目指针，未找到返回NULL
 */
static ParamEntry* find_param_entry(const char *param_name)
{
    if (!param_name) return NULL;

    for (int i = 0; param_table[i].name != NULL; i++) {
        if (strcmp(param_name, param_table[i].name) == 0) {
            return &param_table[i];
        }
    }
    return NULL;
}

/**
 * @brief 读取单个整型参数
 * @param param_name 参数名（如"flex_SD"、"board_id"等）
 * @param out_value 输出的参数值
 * @return 0表示成功，-1表示参数名不存在
 */
int param_get_int(const char *param_name, int *out_value)
{
    ParamEntry *entry = find_param_entry(param_name);
    if (!entry || entry->type != PARAM_TYPE_INT) {
        LOG_WARN("param_get_int: 参数名 '%s' 不存在或类型不匹配\n", param_name);
        return -1;
    }

    *out_value = *((int*)entry->ptr);
    return 0;
}

/**
 * @brief 设置单个整型参数
 * @param param_name 参数名（如"flex_SD"、"board_id"等）
 * @param value 要设置的值
 * @return 0表示成功，-1表示参数名不存在
 */
int param_set_int(const char *param_name, int value)
{
    ParamEntry *entry = find_param_entry(param_name);
    if (!entry || entry->type != PARAM_TYPE_INT) {
        LOG_WARN("param_set_int: 参数名 '%s' 不存在或类型不匹配\n", param_name);
        return -1;
    }

    *((int*)entry->ptr) = value;
    entry->changed = 1;  // 标记参数已变更
    LOG_INFO("param_set_int: 已设置 %s = %d\n", param_name, value);
    return 0;
}

/**
 * @brief 读取单个浮点型参数
 * @param param_name 参数名（如"runZ_mix_adc"、"runH_a1"等）
 * @param out_value 输出的参数值
 * @return 0表示成功，-1表示参数名不存在
 */
int param_get_float(const char *param_name, float *out_value)
{
    ParamEntry *entry = find_param_entry(param_name);
    if (!entry || entry->type != PARAM_TYPE_FLOAT) {
        LOG_WARN("param_get_float: 参数名 '%s' 不存在或类型不匹配\n", param_name);
        return -1;
    }

    *out_value = *((float*)entry->ptr);
    return 0;
}

/**
 * @brief 设置单个浮点型参数
 * @param param_name 参数名（如"runZ_mix_adc"、"runH_a1"等）
 * @param value 要设置的值
 * @return 0表示成功，-1表示参数名不存在
 */
int param_set_float(const char *param_name, float value)
{
    ParamEntry *entry = find_param_entry(param_name);
    if (!entry || entry->type != PARAM_TYPE_FLOAT) {
        LOG_WARN("param_set_float: 参数名 '%s' 不存在或类型不匹配\n", param_name);
        return -1;
    }

    *((float*)entry->ptr) = value;
    entry->changed = 1;  // 标记参数已变更
    LOG_INFO("param_set_float: 已设置 %s = %f\n", param_name, value);
    return 0;
}

/**
 * @brief 读取单个短整型参数
 * @param param_name 参数名（如"ip_port"、"flexTalarm"等）
 * @param out_value 输出的参数值
 * @return 0表示成功，-1表示参数名不存在
 */
int param_get_short(const char *param_name, short *out_value)
{
    ParamEntry *entry = find_param_entry(param_name);
    if (!entry || entry->type != PARAM_TYPE_SHORT) {
       LOG_WARN("param_get_short: 参数名 '%s' 不存在或类型不匹配\n", param_name);
        return -1;
    }

    *out_value = *((short*)entry->ptr);
    return 0;
}

/**
 * @brief 设置单个短整型参数
 * @param param_name 参数名（如"ip_port"、"flexTalarm"等）
 * @param value 要设置的值
 * @return 0表示成功，-1表示参数名不存在
 */
int param_set_short(const char *param_name, short value)
{
    ParamEntry *entry = find_param_entry(param_name);
    if (!entry || entry->type != PARAM_TYPE_SHORT) {
       LOG_WARN("param_set_short: 参数名 '%s' 不存在或类型不匹配\n", param_name);
        return -1;
    }

    *((short*)entry->ptr) = value;
    entry->changed = 1;  // 标记参数已变更
   LOG_INFO("param_set_short: 已设置 %s = %d\n", param_name, value);
    return 0;
}

// ============================================================================
// 便捷JSON读写函数实现
// ============================================================================

/**
 * @brief 从JSON文件读取参数，赋值给FlashInfo
 * @param file JSON文件路径
 * @param param_name 参数名（如"board_id"、"run_a1"等）
 * @return 0成功，-1参数名不存在，-2文件读取失败
 */
EXPORT
int Read_Data_From_Json(const char *file, const char *param_name)
{
    if (!file || !param_name) {
       LOG_INFO("Read_Data_From_Json: 文件路径或参数名为空\n");
        return -1;
    }

    // 查找参数在表中的位置
    ParamEntry *entry = find_param_entry(param_name);
    if (!entry) {
       LOG_INFO("Read_Data_From_Json: 参数名 '%s' 不存在\n", param_name);
        return -1;
    }

    // 读取JSON文件
    FILE *f = fopen(file, "rb");
    if (!f) {
       LOG_INFO("Read_Data_From_Json: 无法打开文件: %s\n", file);
        return -2;
    }

    if (fseek(f, 0, SEEK_END) != 0) { fclose(f); return -2; }
    long sz = ftell(f);
    if (sz <= 0) { fclose(f); return -2; }
    if (fseek(f, 0, SEEK_SET) != 0) { fclose(f); return -2; }

    char *buf = (char*)malloc(sz + 1);
    if (!buf) { fclose(f); return -2; }
    size_t readn = fread(buf, 1, sz, f);
    fclose(f);
    buf[readn] = '\0';

    // 构造JSON键名（添加引号）
    char key[128];
    snprintf(key, sizeof(key), "\"%s\"", param_name);

    int tmpi;
    double tmpd;
    int found = 0;

    // 根据参数类型解析并赋值
    switch (entry->type) {
        case PARAM_TYPE_INT:
            if (parse_int_from_buf(buf, key, &tmpi) == 0) {
                *((int*)entry->ptr) = tmpi;
                entry->changed = 0;  // 加载后清除变更标志
                found = 1;
               LOG_INFO("Read_Data_From_Json: 读取 %s = %d (赋值给FlashInfo)\n", param_name, tmpi);
            }
            break;

        case PARAM_TYPE_SHORT:
            if (parse_int_from_buf(buf, key, &tmpi) == 0) {
                *((short*)entry->ptr) = (short)tmpi;
                entry->changed = 0;
                found = 1;
               LOG_INFO("Read_Data_From_Json: 读取 %s = %d (赋值给FlashInfo)\n", param_name, tmpi);
            }
            break;

        case PARAM_TYPE_FLOAT:
            if (parse_double_from_buf(buf, key, &tmpd) == 0) {
                *((float*)entry->ptr) = (float)tmpd;
                entry->changed = 0;
                found = 1;
               LOG_INFO("Read_Data_From_Json: 读取 %s = %.6f (赋值给FlashInfo)\n", param_name, tmpd);
            }
            break;

        case PARAM_TYPE_CHAR_ARRAY:
            {
                unsigned char arr[16];  // 假设最大数组长度不超过16
                int count = parse_string_array_from_buf(buf, key, arr, entry->array_size);
                if (count > 0) {
                    memcpy(entry->ptr, arr, count);
                    entry->changed = 0;
                    found = 1;
                   LOG_INFO("Read_Data_From_Json: 读取 %s 数组，长度=%d (赋值给FlashInfo)\n", param_name, count);
                }
            }
            break;
    }

    free(buf);

    if (!found) {
       LOG_INFO("Read_Data_From_Json: 在文件中未找到参数 '%s'\n", param_name);
        return -2;
    }

    return 0;
}

/**
 * @brief 修改JSON文件中的参数值
 * @param file JSON文件路径
 * @param param_name 参数名（如"board_id"、"run_a1"等）
 * @param value 要写入的数值（支持整数和浮点数）
 * @return 0成功，-1参数名不存在，-2文件读取失败，-3文件写入失败
 */
EXPORT
int Write_Data_To_Json(const char *file, const char *param_name, double value)
{
    if (!file || !param_name) {
       LOG_INFO("Write_Data_To_Json: 文件路径或参数名为空\n");
        return -1;
    }

    // 查找参数在表中的位置
    ParamEntry *entry = find_param_entry(param_name);
    if (!entry) {
       LOG_INFO("Write_Data_To_Json: 参数名 '%s' 不存在\n", param_name);
        return -1;
    }

    // 读取原JSON文件内容
    FILE *f = fopen(file, "rb");
    if (!f) {
       LOG_INFO("Write_Data_To_Json: 无法打开文件: %s\n", file);
        return -2;
    }

    if (fseek(f, 0, SEEK_END) != 0) { fclose(f); return -2; }
    long sz = ftell(f);
    if (sz <= 0) { fclose(f); return -2; }
    if (fseek(f, 0, SEEK_SET) != 0) { fclose(f); return -2; }

    char *buf = (char*)malloc(sz + 1);
    if (!buf) { fclose(f); return -2; }
    size_t readn = fread(buf, 1, sz, f);
    fclose(f);
    buf[readn] = '\0';

    // 构造JSON键名
    char key[128];
    snprintf(key, sizeof(key), "\"%s\"", param_name);

    // 查找参数在JSON中的位置
    char *p = strstr(buf, key);
    if (!p) {
       LOG_INFO("Write_Data_To_Json: 在文件中未找到参数 '%s'\n", param_name);
        free(buf);
        return -2;
    }

    // 找到冒号的位置
    p = strchr(p, ':');
    if (!p) {
       LOG_INFO("Write_Data_To_Json: JSON格式错误，找不到冒号\n");
        free(buf);
        return -2;
    }
    p++; // 跳过 ':'

    // 跳过空白
    while (*p && (*p == ' ' || *p == '\t')) p++;

    // 根据参数类型确定数值格式和长度
    char new_value_str[64];
    int new_len;

    switch (entry->type) {
        case PARAM_TYPE_INT:
            new_len = snprintf(new_value_str, sizeof(new_value_str), "%d", (int)value);
            break;
        case PARAM_TYPE_SHORT:
            new_len = snprintf(new_value_str, sizeof(new_value_str), "%d", (int)value);
            break;
        case PARAM_TYPE_FLOAT:
            new_len = snprintf(new_value_str, sizeof(new_value_str), "%.6f", value);
            break;
        case PARAM_TYPE_CHAR_ARRAY:
            // 支持数组类型参数的修改（如 remoteip）
            {
                unsigned int ip_val = (unsigned int)value;
                unsigned char byte0 = (ip_val >> 24) & 0xFF;
                unsigned char byte1 = (ip_val >> 16) & 0xFF;
                unsigned char byte2 = (ip_val >> 8) & 0xFF;
                unsigned char byte3 = ip_val & 0xFF;
                new_len = snprintf(new_value_str, sizeof(new_value_str), "[%d,%d,%d,%d]",
                                   byte0, byte1, byte2, byte3);
               LOG_INFO("Write_Data_To_Json: 数组参数 '%s' 新值 = %s\n", param_name, new_value_str);
            }
            break;
        default:
            new_len = snprintf(new_value_str, sizeof(new_value_str), "%.6f", value);
            break;
    }

    // 确定要替换的范围（从当前位置到数值结束）
    char *start = p;
    char *end = p;

    // 数组类型需要特殊处理：找到整个数组范围 [...]
    if (entry->type == PARAM_TYPE_CHAR_ARRAY) {
        // 找到数组开始 [
        while (*end && *end != '[') end++;
        if (*end == '[') {
            start = end;
            end++;
            // 找到数组结束 ]
            int bracket_level = 1;
            while (*end && bracket_level > 0) {
                if (*end == '[') bracket_level++;
                else if (*end == ']') bracket_level--;
                end++;
            }
        }
    } else {
        // 跳过数字和小数点
        while (*end && (isdigit((unsigned char)*end) || *end == '.' || *end == '+' || *end == '-' || *end == 'e' || *end == 'E')) {
            end++;
        }

        // 如果是整数且后面紧跟着小数点，也要跳过
        if (*end == '.') {
            end++;
            while (*end && isdigit((unsigned char)*end)) end++;
        }
    }

    // 计算新内容的长度
    size_t prefix_len = start - buf;
    size_t suffix_len = readn - (end - buf);
    size_t new_total_len = prefix_len + new_len + suffix_len + 1;

    // 分配新缓冲区
    char *new_buf = (char*)malloc(new_total_len);
    if (!new_buf) {
        free(buf);
        return -3;
    }

    // 构造新内容
    memcpy(new_buf, buf, prefix_len);
    memcpy(new_buf + prefix_len, new_value_str, new_len);
    memcpy(new_buf + prefix_len + new_len, end, suffix_len);
    new_buf[new_total_len - 1] = '\0';

//    LOG_INFO("Write_Data_To_Json: 修改 %s = %s (原始值 = %.6f)\n", param_name, new_value_str, value);

    free(buf);

    // 创建临时文件并写入
    char tmp_path[PATH_MAX];
    snprintf(tmp_path, sizeof(tmp_path), "%s.tmp", file);

    FILE *tmp_f = fopen(tmp_path, "w");
    if (!tmp_f) {
       LOG_INFO("Write_Data_To_Json: 无法创建临时文件\n");
        free(new_buf);
        return -3;
    }

    if (fwrite(new_buf, 1, strlen(new_buf), tmp_f) != strlen(new_buf)) {
       LOG_INFO("Write_Data_To_Json: 写入临时文件失败\n");
        fclose(tmp_f);
        unlink(tmp_path);
        free(new_buf);
        return -3;
    }

    fclose(tmp_f);
    free(new_buf);

    // 原子替换原文件
    if (rename(tmp_path, file) != 0) {
       LOG_INFO("Write_Data_To_Json: 重命名临时文件失败\n");
        unlink(tmp_path);
        return -3;
    }

    // 同时更新FlashInfo中的值
    switch (entry->type) {
        case PARAM_TYPE_INT:
            *((int*)entry->ptr) = (int)value;
            entry->changed = 1;
            break;
        case PARAM_TYPE_SHORT:
            *((short*)entry->ptr) = (short)value;
            entry->changed = 1;
            break;
        case PARAM_TYPE_FLOAT:
            *((float*)entry->ptr) = (float)value;
            entry->changed = 1;
            break;
        case PARAM_TYPE_CHAR_ARRAY:
            // 数组类型不支持直接数值更新，无需处理
            break;
    }

    //printf("Write_Data_To_Json: 已成功修改文件 %s 中的参数 %s\n", file, param_name);
    return 0;
}

// ============================================================================
// 测试函数
// ============================================================================

/**
 * @brief 从JSON文件读取board_id并赋值给FlashInfo
 * @details 只读取，不进行任何修改操作
 * 使用方法: 在main函数或其他地方调用 test_param_interface();
 */
EXPORT
void test_param_interface(void)
{
   LOG_INFO("\n========================================\n");
   LOG_INFO("  从JSON文件读取board_id到FlashInfo\n");
   LOG_INFO("========================================\n\n");

    const char *config_file = CONFIG_FILE_PATH;
   LOG_INFO("配置文件路径: %s\n", config_file);

    // 从JSON文件读取board_id并赋值给FlashInfo，打印结果验证
    int ret = Read_Data_From_Json(config_file, "board_id");
    if (ret == 0) {
       LOG_INFO("  读取成功: FlashInfo.board_id = %d\n", FlashInfo.board_id);
    } else {
       LOG_INFO("  读取失败 (错误码: %d)\n", ret);
    }

   LOG_INFO("\n========================================\n");
   LOG_INFO("  读取完成\n");
   LOG_INFO("========================================\n\n");
}



/**
 * 加载配置参数
 */
int Load_Config(void)
{
    int ret;
    FILE *fp;
    //const char *config_path = "/home/linux/test/0423/linux_shuttle_para/Web/config/config.json";
    const char *config_path = CONFIG_FILE_PATH;
    // 检查配置文件是否存在
    fp = fopen(config_path, "r");
    if (fp == NULL) {
        // 配置文件不存在，创建默认配置文件（所有参数值为0）
        fprintf(stderr, "[Load_Config] 配置文件不存在，创建默认配置文件\n");
        fp = fopen(config_path, "w");
        if (fp != NULL) {
            fprintf(fp, "{\n");
            fprintf(fp, "  \"MakeTime\": [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],\n");
            fprintf(fp, "  \"board_id\": 0,\n");
            fprintf(fp, "  \"ip_addr\": [0, 0, 0, 0],\n");
            fprintf(fp, "  \"TP_sacn_point\": [0, 0, 0, 0],\n");
            fprintf(fp, "  \"ip_port\": 0,\n");
            fprintf(fp, "  \"ip_wifi\": [0, 0, 0, 0],\n");
            fprintf(fp, "  \"speedS\": 0.0,\n");
            fprintf(fp, "  \"Mileage\": 0.0,\n");
            fprintf(fp, "  \"HMileage\": 0.0,\n");
            fprintf(fp, "  \"flex_num\": 0,\n");
            fprintf(fp, "  \"flex_SD\": 0.0,\n");
            fprintf(fp, "  \"flex_DD\": 0.0,\n");
            fprintf(fp, "  \"flex_Up_DD\": 0.0,\n");
            fprintf(fp, "  \"run_Vmax\": 0.0,\n");
            fprintf(fp, "  \"run_aa\": 0.0,\n");
            fprintf(fp, "  \"run_a1\": 0.0,\n");
            fprintf(fp, "  \"run_a2\": 0.0,\n");
            fprintf(fp, "  \"runH_Vmax\": 0.0,\n");
            fprintf(fp, "  \"runH_aa\": 0.0,\n");
            fprintf(fp, "  \"runH_a1\": 0.0,\n");
            fprintf(fp, "  \"runH_a2\": 0.0,\n");
            fprintf(fp, "  \"runH_down\": 0,\n");
            fprintf(fp, "  \"runZ_mix_adc\": 0.0,\n");
            fprintf(fp, "  \"runH_mix_adc\": 0.0,\n");
            fprintf(fp, "  \"runZ_s\": 0.0,\n");
            fprintf(fp, "  \"runH_s\": 0.0,\n");
            fprintf(fp, "  \"runZ_k\": 0.0,\n");
            fprintf(fp, "  \"runH_k\": 0.0,\n");
            fprintf(fp, "  \"runZ_s0\": 0.0,\n");
            fprintf(fp, "  \"runH_s0\": 0.0,\n");
            fprintf(fp, "  \"DvalueS\": 0.0,\n");
            fprintf(fp, "  \"DvalueC\": 0.0,\n");
            fprintf(fp, "  \"speedC\": 0.0,\n");
            fprintf(fp, "  \"remoteip\": [0, 0, 0, 0],\n");
            fprintf(fp, "  \"udp_demo_port\": 0,\n");
            fprintf(fp, "  \"udp_rev_port\": 0,\n");
            fprintf(fp, "  \"flex_SD_put\": 0.0,\n");
            fprintf(fp, "  \"flex_Up_put\": 0.0,\n");
            fprintf(fp, "  \"ZCorrection_mode\": 0,\n");
            fprintf(fp, "  \"HCorrection_mode\": 0,\n");
            fprintf(fp, "  \"ZCollision_mode\": 0,\n");
            fprintf(fp, "  \"HCollision_mode\": 0,\n");
            fprintf(fp, "  \"factorytest_mode\": 0,\n");
            fprintf(fp, "  \"shukong_mode\": 0,\n");
            fprintf(fp, "  \"close_hole_location\": 0,\n");
            fprintf(fp, "  \"runZ_down\": 0,\n");
            fprintf(fp, "  \"runZ_keep\": 0,\n");
            fprintf(fp, "  \"runH_keep\": 0\n");







            fprintf(fp, "}\n");
            fclose(fp);
            fprintf(stderr, "[Load_Config] 已创建默认配置文件: %s\n", config_path);
        } else {
            fprintf(stderr, "[Load_Config] 警告: 无法创建默认配置文件: %s\n", config_path);
        }
    } else {
        // 配置文件存在，关闭文件指针
        fclose(fp);
        fprintf(stderr, "[Load_Config] 配置文件已存在: %s\n", config_path);
    }

    // 从配置文件加载参数
    ret = load_config_file(NULL);  // NULL表示使用默认路径CONFIG_FILE_PATH
    if (ret != 0) {
        fprintf(stderr, "[Load_Config] 从配置文件加载参数失败，使用默认值\n");
        // 加载失败时使用默认值
        FlashInfo.flex_SD = 43;
        FlashInfo.flex_SD_put = 100;
        FlashInfo.board_id = 1;
        FlashInfo.DvalueS = 400;
        FlashInfo.runZ_mix_adc = 0.012f;
        FlashInfo.runH_a1 = 0.3f;
        FlashInfo.runH_a2 = 0.3f;
        FlashInfo.runH_Vmax = 0.3f;
        FlashInfo.DvalueC = 400;
        FlashInfo.runH_mix_adc = 0.012f;
        FlashInfo.HCollision_mode = 1;
        FlashInfo.ZCollision_mode = 1;
        FlashInfo.runZ_s0 = 1.012f;
        FlashInfo.runH_s0 = 1.012f;
        FlashInfo.run_a1 = 0.3f;
        FlashInfo.run_a2 = 0.3f;
        FlashInfo.run_Vmax = 0.3f;
        FlashInfo.pos_k = 1.0f;
        FlashInfo.pos_k_H = 1.0f;
    } else {
        fprintf(stderr, "[Load_Config] 成功从配置文件加载参数\n");
    }

    // 设置RAM数据（这些参数通常不在配置文件中）
    // RamData.run_mode = 2;
    // Flash_ready = 1;
    // RamData.jack_dir = 0;

    return 0;
}


// libparam_set.so 仅向 Python ctypes 暴露 JSON 读写接口；
// 下方 Process_FlashInfo_Changes() 依赖主控的 app_show_data / scan_data / Set_Web_Show_Data，仅编入 linux_shuttle。
#ifndef PARAM_SET_SHARED_LIB
/**
 * @brief 处理 FlashInfo 参数修改
 * @details 检查 show_data[251] 的值，根据参数类型从 config.json 重新加载对应参数
 * 参数类型定义：
 *   1: board_id (穿梭车编号)
 *   2: run_a1 (直行加速度)
 *   3: runH_a1 (横行加速度)
 *   4: flex_SD (切横行电机旋转圈数)
 *   5: remoteip (远端服务器IP)
 *   6: run_a2 (直行减速度)
 *   7: runH_a2 (横行减速度)
 *   8: flex_DD (切直行电机旋转圈数)
 *   9: udp_rev_port (远端接收端口号)
 *   10: runZ_mix_adc (直行定位速度)
 *   11: runH_mix_adc (横行定位速度)
 *   12: flex_SD_put (举起脉冲数)
 *   13: udp_demo_port (远端上传端口号)
 *   14: speedS (直行点动转速)
 *   15: speedC (横行点动转速)
 *   16: flex_s_omore (跑Java脚本/接rcs系统)
 *   17: run_Vmax (直行最大速度)
 *   18: runH_Vmax (横行最大速度)
 *   19: flex_Up_DD (提升机检测)
 *   20: DvalueS (直行编码器容差值)
 *   21: DvalueC (横行编码器容差值)
 *   22: jiaozheng (RFID扫码矫正)
 *   23: pos_k (直行编码器系数)
 *   24: pos_k_H (横行编码器系数)
 *   25: runZ_s (顶升电机找原点时的转速)
 *   26: runZ_s0 (直提前减速位移)
 *   27: runH_s0 (横行重载系数)
 *   28: runH_s (顶升电机最大转速)
 *   29: pos_k (直行驱动轮脉冲修正系数)
 *   30: pos_k_H (横行驱动轮脉冲修正系数)
 */
// ... existing code ...


void Process_FlashInfo_Changes(void)
{
    extern unsigned char app_show_data[254];

    // 检查是否有 FlashInfo 参数被修改
    unsigned char param_change_type = RamData.web_para_change;
    if (param_change_type == 0) {
        return;  // 无参数修改
    }

   LOG_INFO("[task] FlashInfo 参数修改检测：type=%d\n", param_change_type);

    // 根据参数类型从配置文件重新加载对应参数
    // Python 端已经将新值保存到 config.json，C 端只需重新加载
    const char *param_name = NULL;
    const char *param_desc = NULL;

    // 根据标志位值获取对应的参数名
    switch (param_change_type) {
        case 1:  param_name = "board_id"; param_desc = "穿梭车编号"; break;
        case 2:  param_name = "run_a1"; param_desc = "直行加速度"; break;
        case 3:  param_name = "runH_a1"; param_desc = "横行加速度"; break;
        case 4:  param_name = "flex_SD"; param_desc = "切横行电机旋转圈数"; break;
        case 5:  param_name = "remoteip"; param_desc = "远端服务器 IP"; break;
        case 6:  param_name = "run_a2"; param_desc = "直行减速度"; break;
        case 7:  param_name = "runH_a2"; param_desc = "横行减速度"; break;
        case 8:  param_name = "flex_DD"; param_desc = "切直行电机旋转圈数"; break;
        case 9:  param_name = "udp_rev_port"; param_desc = "远端接收端口号"; break;
        case 10: param_name = "runZ_mix_adc"; param_desc = "直行定位速度"; break;
        case 11: param_name = "runH_mix_adc"; param_desc = "横行定位速度"; break;
        case 12: param_name = "flex_SD_put"; param_desc = "举起脉冲数"; break;
        case 13: param_name = "udp_demo_port"; param_desc = "远端上传端口号"; break;
        case 14: param_name = "speedS"; param_desc = "直行点动转速"; break;
        case 15: param_name = "speedC"; param_desc = "横行点动转速"; break;
        case 16: param_name = "flex_s_omore"; param_desc = "跑 Java 脚本/接 rcs 系统"; break;
        case 17: param_name = "run_Vmax"; param_desc = "直行最大速度"; break;
        case 18: param_name = "runH_Vmax"; param_desc = "横行最大速度"; break;
        case 19: param_name = "flex_Up_DD"; param_desc = "提升机检测"; break;
        case 20: param_name = "DvalueS"; param_desc = "直行编码器容差值"; break;
        case 21: param_name = "DvalueC"; param_desc = "横行编码器容差值"; break;
        case 22: param_name = "jiaozheng"; param_desc = "RFID 扫码矫正"; break;
        case 23: param_name = "pos_k"; param_desc = "直行编码器系数"; break;
        case 24: param_name = "pos_k_H"; param_desc = "横行编码器系数"; break;
        case 25: param_name = "runZ_s"; param_desc = "顶升电机找原点时的转速"; break;
        case 26: param_name = "runZ_s0"; param_desc = "直提前减速位移"; break;
        case 27: param_name = "runH_s0"; param_desc = "横行重载系数"; break;
        case 28: param_name = "runH_s"; param_desc = "顶升电机最大转速"; break;
        case 29: param_name = "pos_k"; param_desc = "直行驱动轮脉冲修正系数"; break;
        case 30: param_name = "pos_k_H"; param_desc = "横行驱动轮脉冲修正系数"; break;
        case 41: param_name = "ZCorrection_mode"; param_desc = "直行矫正"; break;
        case 42: param_name = "HCorrection_mode"; param_desc = "横行矫正"; break;
        case 43: param_name = "ZCollision_mode"; param_desc = "直行防撞"; break;
        case 44: param_name = "HCollision_mode"; param_desc = "横行防撞"; break;
        case 45: param_name = "factorytest_mode"; param_desc = "工厂测试"; break;
        case 46: param_name = "shukong_mode"; param_desc = "关闭孔定位"; break;
        case 47: param_name = "TP_sacn_point"; param_desc = "rfid码设置"; break;
        case 48: param_name = "TCP_UDP_type"; param_desc = "TCP/UDP 类型"; break;

        default:
            fprintf(stderr, "[task] 未知的参数类型：%d\n", param_change_type);
            app_show_data[251] = 0;
            return;
    }

    if (param_name) {
       LOG_INFO("[task] 正在重新加载参数 [%d]: %s (%s)\n", param_change_type, param_name, param_desc);

        // 从配置文件重新加载所有参数（简单起见，重新加载整个配置）
        int ret = load_config_file(NULL);
        if (ret == 0) {
           LOG_INFO("[task] 参数 [%d] %s 已成功从 config.json 重新加载\n", param_change_type, param_desc);

            // ========== 关键修复：同步到 app_show_data 并立即推送到 web_data.c ==========
            if (param_change_type == 1) {  // board_id
                app_show_data[120] = (FlashInfo.board_id >> 8) & 0xFF;  // 高位
                app_show_data[121] = FlashInfo.board_id & 0xFF;         // 低位
               LOG_INFO("[task] ✓ 已同步 board_id=%d 到 app_show_data[120:121]\n", FlashInfo.board_id);
                
                // 关键：立即同步到 web_data.c 的 show_data，这样 Python 端才能读到
                Set_Web_Show_Data(app_show_data, SHOW_DATA_SIZE);
               LOG_INFO("[task] ✓ 已调用 Set_Web_Show_Data() 推送到 web_data.c\n");
                
                // 添加详细调试：打印 app_show_data[120:121] 的值
               LOG_INFO("[task] DEBUG: app_show_data[120]=%d, app_show_data[121]=%d\n", 
                       app_show_data[120], app_show_data[121]);
            }
            else if (param_change_type == 2) {  // run_a1 直行加速度
                app_show_data[122] = (int)(FlashInfo.run_a1 * 10);
               LOG_INFO("[task] ✓ 已同步 run_a1=%.3f 到 app_show_data[122]=%d\n", FlashInfo.run_a1, app_show_data[122]);
                
                // 立即同步到 web_data.c
                Set_Web_Show_Data(app_show_data, SHOW_DATA_SIZE);
               LOG_INFO("[task] ✓ 已调用 Set_Web_Show_Data() 推送到 web_data.c\n");
            }
            else if (param_change_type == 3) {  // runH_a1 横行加速度
                app_show_data[123] = (int)(FlashInfo.runH_a1 * 10);
               LOG_INFO("[task] ✓ 已同步 runH_a1=%.3f 到 app_show_data[123]=%d\n", FlashInfo.runH_a1, app_show_data[123]);
                
                // 立即同步到 web_data.c
                Set_Web_Show_Data(app_show_data, SHOW_DATA_SIZE);
               LOG_INFO("[task] ✓ 已调用 Set_Web_Show_Data() 推送到 web_data.c\n");
            }
            else if (param_change_type == 4) {  // flex_SD 切横行电机旋转圈数
                {
                    int val = (int)FlashInfo.flex_SD;
                    app_show_data[124] = (val >> 16) & 0xFF;
                    app_show_data[125] = (val >> 8) & 0xFF;
                    app_show_data[126] = val & 0xFF;
                   LOG_INFO("[task] ✓ 已同步 flex_SD=%d 到 app_show_data[124:126]=[%d,%d,%d]\n",
                           (int)FlashInfo.flex_SD, app_show_data[124], app_show_data[125], app_show_data[126]);
                }
                
                // 立即同步到 web_data.c
                Set_Web_Show_Data(app_show_data, SHOW_DATA_SIZE);
               LOG_INFO("[task] ✓ 已调用 Set_Web_Show_Data() 推送到 web_data.c\n");
            }
            else if (param_change_type == 5) {  // remoteip 远端服务器IP
                app_show_data[127] = FlashInfo.remoteip[0];
                app_show_data[128] = FlashInfo.remoteip[1];
                app_show_data[129] = FlashInfo.remoteip[2];
                app_show_data[130] = FlashInfo.remoteip[3];
               LOG_INFO("[task] ✓ 已同步 remoteip=%d.%d.%d.%d 到 app_show_data[127:130]\n",
                       FlashInfo.remoteip[0], FlashInfo.remoteip[1],
                       FlashInfo.remoteip[2], FlashInfo.remoteip[3]);
                
                // 立即同步到 web_data.c
                Set_Web_Show_Data(app_show_data, SHOW_DATA_SIZE);
               LOG_INFO("[task] ✓ 已调用 Set_Web_Show_Data() 推送到 web_data.c\n");
            }
            else if (param_change_type == 6) {  // run_a2 直行减速度
                app_show_data[131] = (int)(FlashInfo.run_a2 * 10);
               LOG_INFO("[task] ✓ 已同步 run_a2=%.3f 到 app_show_data[131]=%d\n", FlashInfo.run_a2, app_show_data[131]);
                
                // 立即同步到 web_data.c
                Set_Web_Show_Data(app_show_data, SHOW_DATA_SIZE);
               LOG_INFO("[task] ✓ 已调用 Set_Web_Show_Data() 推送到 web_data.c\n");
            }
            else if (param_change_type == 7) {  // runH_a2 横行减速度
                app_show_data[132] = (int)(FlashInfo.runH_a2 * 10);
               LOG_INFO("[task] ✓ 已同步 runH_a2=%.3f 到 app_show_data[132]=%d\n", FlashInfo.runH_a2, app_show_data[132]);
                
                // 立即同步到 web_data.c
                Set_Web_Show_Data(app_show_data, SHOW_DATA_SIZE);
               LOG_INFO("[task] ✓ 已调用 Set_Web_Show_Data() 推送到 web_data.c\n");
            }
            else if (param_change_type == 8) {  // flex_DD 切直行电机旋转圈数
                {
                    int val = (int)FlashInfo.flex_DD;
                    app_show_data[133] = (val >> 16) & 0xFF;
                    app_show_data[134] = (val >> 8) & 0xFF;
                    app_show_data[135] = val & 0xFF;
                   LOG_INFO("[task] ✓ 已同步 flex_DD=%d 到 app_show_data[133:135]=[%d,%d,%d]\n",
                           (int)FlashInfo.flex_DD, app_show_data[133], app_show_data[134], app_show_data[135]);
                }
                
                // 立即同步到 web_data.c
                Set_Web_Show_Data(app_show_data, SHOW_DATA_SIZE);
               LOG_INFO("[task] ✓ 已调用 Set_Web_Show_Data() 推送到 web_data.c\n");
            }
            else if (param_change_type == 9) {  // udp_rev_port 远端接收端口号
                app_show_data[136] = (FlashInfo.udp_rev_port >> 8) & 0xFF;
                app_show_data[137] = FlashInfo.udp_rev_port & 0xFF;
               LOG_INFO("[task] ✓ 已同步 udp_rev_port=%d 到 app_show_data[136:137]\n", FlashInfo.udp_rev_port);
                
                Set_Web_Show_Data(app_show_data, SHOW_DATA_SIZE);
            }
            else if (param_change_type == 10) {  // runZ_mix_adc 直行定位速度
                {
                    int val = (int)(FlashInfo.runZ_mix_adc * 10000);
                    app_show_data[138] = (val >> 8) & 0xFF;
                    app_show_data[139] = val & 0xFF;
                   LOG_INFO("[task] ✓ 已同步 runZ_mix_adc=%.6f 到 app_show_data[138:139]\n", FlashInfo.runZ_mix_adc);
                }
                
                Set_Web_Show_Data(app_show_data, SHOW_DATA_SIZE);
            }
            else if (param_change_type == 11) {  // runH_mix_adc 横行定位速度
                {
                    int val = (int)(FlashInfo.runH_mix_adc * 10000);
                    app_show_data[140] = (val >> 8) & 0xFF;
                    app_show_data[141] = val & 0xFF;
                   LOG_INFO("[task] ✓ 已同步 runH_mix_adc=%.6f 到 app_show_data[140:141]\n", FlashInfo.runH_mix_adc);
                }
                
                Set_Web_Show_Data(app_show_data, SHOW_DATA_SIZE);
            }
            else if (param_change_type == 12) {  // flex_SD_put 举起脉冲数
                {
                    int val = (int)FlashInfo.flex_SD_put;
                    app_show_data[142] = (val >> 16) & 0xFF;
                    app_show_data[143] = (val >> 8) & 0xFF;
                    app_show_data[144] = val & 0xFF;
                   LOG_INFO("[task] ✓ 已同步 flex_SD_put=%d 到 app_show_data[142:144]\n", (int)FlashInfo.flex_SD_put);
                }
                
                Set_Web_Show_Data(app_show_data, SHOW_DATA_SIZE);
            }
            else if (param_change_type == 13) {  // udp_demo_port 远端上传端口号
                app_show_data[145] = (FlashInfo.udp_demo_port >> 8) & 0xFF;
                app_show_data[146] = FlashInfo.udp_demo_port & 0xFF;
               LOG_INFO("[task] ✓ 已同步 udp_demo_port=%d 到 app_show_data[145:146]\n", FlashInfo.udp_demo_port);
                
                Set_Web_Show_Data(app_show_data, SHOW_DATA_SIZE);
            }
            else if (param_change_type == 14) {  // speedS 直行点动转速
                app_show_data[147] = (int)(FlashInfo.speedS * 10);
               LOG_INFO("[task] ✓ 已同步 speedS=%.3f 到 app_show_data[147]=%d\n", FlashInfo.speedS, app_show_data[147]);
                
                Set_Web_Show_Data(app_show_data, SHOW_DATA_SIZE);
            }
            else if (param_change_type == 15) {  // speedC 横行点动转速
                app_show_data[148] = (int)(FlashInfo.speedC * 10);
               LOG_INFO("[task] ✓ 已同步 speedC=%.3f 到 app_show_data[148]=%d\n", FlashInfo.speedC, app_show_data[148]);
                
                Set_Web_Show_Data(app_show_data, SHOW_DATA_SIZE);
            }
            else if (param_change_type == 16) {  // flex_s_omore 跑Java脚本/接rcs系统
                app_show_data[153] = (int)FlashInfo.flex_s_omore;
               LOG_INFO("[task] ✓ 已同步 flex_s_omore=%.3f 到 app_show_data[153]=%d\n", FlashInfo.flex_s_omore, app_show_data[153]);
                
                Set_Web_Show_Data(app_show_data, SHOW_DATA_SIZE);
            }
            else if (param_change_type == 17) {  // run_Vmax 直行最大速度
                app_show_data[154] = (int)(FlashInfo.run_Vmax * 10);
               LOG_INFO("[task] ✓ 已同步 run_Vmax=%.3f 到 app_show_data[154]=%d\n", FlashInfo.run_Vmax, app_show_data[154]);
                
                Set_Web_Show_Data(app_show_data, SHOW_DATA_SIZE);
            }
            else if (param_change_type == 18) {  // runH_Vmax 横行最大速度
                app_show_data[155] = (int)(FlashInfo.runH_Vmax * 10);
               LOG_INFO("[task] ✓ 已同步 runH_Vmax=%.3f 到 app_show_data[155]=%d\n", FlashInfo.runH_Vmax, app_show_data[155]);
                
                Set_Web_Show_Data(app_show_data, SHOW_DATA_SIZE);
            }
            else if (param_change_type == 19) {  // flex_Up_DD 提升机检测
                app_show_data[156] = (int)FlashInfo.flex_Up_DD;
               LOG_INFO("[task] ✓ 已同步 flex_Up_DD=%.3f 到 app_show_data[156]=%d\n", FlashInfo.flex_Up_DD, app_show_data[156]);
                
                Set_Web_Show_Data(app_show_data, SHOW_DATA_SIZE);
            }
            else if (param_change_type == 20) {  // DvalueS 直行编码器容差值
                {
                    int val = (int)FlashInfo.DvalueS;
                    app_show_data[157] = (val >> 8) & 0xFF;
                    app_show_data[158] = val & 0xFF;
                   LOG_INFO("[task] ✓ 已同步 DvalueS=%d 到 app_show_data[157:158]\n", (int)FlashInfo.DvalueS);
                }
                
                Set_Web_Show_Data(app_show_data, SHOW_DATA_SIZE);
            }
            else if (param_change_type == 21) {  // DvalueC 横行编码器容差值
                {
                    int val = (int)FlashInfo.DvalueC;
                    app_show_data[159] = (val >> 8) & 0xFF;
                    app_show_data[160] = val & 0xFF;
                   LOG_INFO("[task] ✓ 已同步 DvalueC=%d 到 app_show_data[159:160]\n", (int)FlashInfo.DvalueC);
                }
                
                Set_Web_Show_Data(app_show_data, SHOW_DATA_SIZE);
            }
            else if (param_change_type == 22) {  // jiaozheng RFID扫码矫正
                app_show_data[161] = (int)FlashInfo.jiaozheng;
               LOG_INFO("[task] ✓ 已同步 jiaozheng=%d 到 app_show_data[161]=%d\n", (int)FlashInfo.jiaozheng, app_show_data[161]);
                
                Set_Web_Show_Data(app_show_data, SHOW_DATA_SIZE);
            }
            else if (param_change_type == 41) {  // 直行矫正（StraightCorrection）
                // 只修改 bit0，不影响其他位
                if (FlashInfo.ZCorrection_mode) {
                    app_show_data[250] |= (1 << 0);  // 置位 bit0
                } else {
                    app_show_data[250] &= ~(1 << 0); // 清零 bit0
                }

               LOG_INFO("[task] ✓ 已同步 ZCorrection_mode=%d 到 app_show_data[250]=%d\n", 
                    (int)FlashInfo.ZCorrection_mode, app_show_data[250]);
                
                Set_Web_Show_Data(app_show_data, SHOW_DATA_SIZE);
            }
            else if (param_change_type == 42) {  // 直行矫正（StraightCorrection）
                // 只修改 bit0，不影响其他位
                if (FlashInfo.ZCorrection_mode) {
                    app_show_data[250] |= (1 << 1);  // 置位 bit0
                } else {
                    app_show_data[250] &= ~(1 << 1); // 清零 bit0
                }

               LOG_INFO("[task] ✓ 已同步 HCorrection_mode=%d 到 app_show_data[250]=%d\n", 
                    (int)FlashInfo.HCorrection_mode, app_show_data[250]);
                
                Set_Web_Show_Data(app_show_data, SHOW_DATA_SIZE);
            }
                        else if (param_change_type == 43) {  // 直行矫正（StraightCorrection）
                // 只修改 bit0，不影响其他位
                if (FlashInfo.ZCorrection_mode) {
                    app_show_data[250] |= (1 << 2);  // 置位 bit0
                } else {
                    app_show_data[250] &= ~(1 << 2); // 清零 bit0
                }

               LOG_INFO("[task] ✓ 已同步 ZCollision_mode=%d 到 app_show_data[250]=%d\n", 
                    (int)FlashInfo.ZCollision_mode, app_show_data[250]);
                
                Set_Web_Show_Data(app_show_data, SHOW_DATA_SIZE);
            }
                        else if (param_change_type == 44) {  // 直行矫正（StraightCorrection）
                // 只修改 bit0，不影响其他位
                if (FlashInfo.HCollision_mode) {
                    app_show_data[250] |= (1 << 3);  // 置位 bit0
                } else {
                    app_show_data[250] &= ~(1 << 3); // 清零 bit0
                }

               LOG_INFO("[task] ✓ 已同步 HCollision_mode=%d 到 app_show_data[250]=%d\n", 
                    (int)FlashInfo.HCollision_mode, app_show_data[250]);
                
                Set_Web_Show_Data(app_show_data, SHOW_DATA_SIZE);
            }
                        else if (param_change_type == 45) {  // 直行矫正（StraightCorrection）
                // 只修改 bit0，不影响其他位
                if (FlashInfo.ZCorrection_mode) {
                    app_show_data[250] |= (1 << 4);  // 置位 bit0
                } else {
                    app_show_data[250] &= ~(1 << 4); // 清零 bit0
                }

               LOG_INFO("[task] ✓ 已同步 factorytest_mode=%d 到 app_show_data[250]=%d\n", 
                    (int)FlashInfo.factorytest_mode, app_show_data[250]);
                
                Set_Web_Show_Data(app_show_data, SHOW_DATA_SIZE);
            }
                else if (param_change_type == 46) {  // 直行矫正（StraightCorrection）
                // 只修改 bit0，不影响其他位
                if (FlashInfo.close_hole_location) {
                    app_show_data[250] |= (1 << 5);  // 置位 bit0
                } else {
                    app_show_data[250] &= ~(1 << 5); // 清零 bit0
                }

               LOG_INFO("[task] ✓ 已同步 close_hole_location=%d 到 app_show_data[250]=%d\n", 
                    (int)FlashInfo.close_hole_location, app_show_data[250]);
                
                Set_Web_Show_Data(app_show_data, SHOW_DATA_SIZE);
            } 
            else if (param_change_type == 47) // rfid码
            {  
                app_show_data[149] = g_scan_data.property; //扫码值
                app_show_data[150] = g_scan_data.x;
                app_show_data[151] = g_scan_data.y;
                app_show_data[152] = g_scan_data.z;
                scan_data.web_buf_change = 1;
               LOG_INFO("已请求写码\n");
                Set_Web_Show_Data(app_show_data, SHOW_DATA_SIZE);
            } 
            else if(param_change_type == 48) //server/client切换
            {
               LOG_INFO("[task] 已切换 TCP_UDP_type=%d（当前纯本地模式暂不启停 PES/WCS 网络线程）\n", FlashInfo.TCP_UDP_type);
                // 当前纯本地模式暂不连接上位机 PES / WCS，后续兼容 PES 时恢复：
                //                if(FlashInfo.TCP_UDP_type == 0)
                //                {
                //                    Tcp_Client_Close();
                //                    Tcp_Server_Stop();
                //                    sleep(1);
                //                    Tcp_Server_Init();
                //
                //                }else if(FlashInfo.TCP_UDP_type == 2)
                //                {
                //                    Tcp_Client_Close();
                //                    Tcp_Server_Stop();
                //                    sleep(1);
                //                    Tcp_Client_Init();
                //                }
            }         
            // 再次推送，确保清除标志位后的状态也同步过去
            Set_Web_Show_Data(app_show_data, SHOW_DATA_SIZE);
        } else {
            fprintf(stderr, "[task] 从配置文件加载参数失败，错误码=%d\n", ret);
        }
    }
    // 关键修复：处理完成后清除标志位，防止循环重载
    RamData.web_para_change = 0;
}
#endif // PARAM_SET_SHARED_LIB
