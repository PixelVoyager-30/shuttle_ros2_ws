#ifndef CSV_UTILS_H
#define CSV_UTILS_H

#ifdef __cplusplus
extern "C" {
#endif

// 按逗号拆分一行CSV，直接在原字符串中写入结束符，并保留空字段。
int CsvSplitLine(char* line, char** fields, int max_fields);

// 将十进制或0x前缀整数解析为int，空值、尾随字符和越界数据均返回失败。
int CsvParseInt(const char* value, int* output);

#ifdef __cplusplus
}
#endif

#endif // CSV_UTILS_H
