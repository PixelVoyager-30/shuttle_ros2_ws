#include "csv_utils.h"

#include <errno.h>
#include <limits.h>
#include <stdlib.h>
#include <string.h>

// 按逗号拆分一行CSV，并保留末尾的空字段。
int CsvSplitLine(char* line, char** fields, int max_fields)
{
    int count = 0;
    char* cursor;

    if (!line || !fields || max_fields <= 0)
        return 0;

    line[strcspn(line, "\r\n")] = '\0';
    cursor = line;
    fields[count++] = cursor;

    while (*cursor && count < max_fields)
    {
        if (*cursor == ',')
        {
            *cursor = '\0';
            fields[count++] = cursor + 1;
        }
        ++cursor;
    }

    return count;
}

// 统一校验CSV和数据库中的整数文本，避免long转换为int时静默溢出。
int CsvParseInt(const char* value, int* output)
{
    char* end = NULL;
    long parsed;

    if (!value || !*value || !output)
        return 0;

    errno = 0;
    parsed = strtol(value, &end, 0);
    if (errno == ERANGE || end == value || *end != '\0' ||
        parsed < INT_MIN || parsed > INT_MAX)
        return 0;

    *output = (int)parsed;
    return 1;
}
