#include <stdio.h>
#include <string.h>

#include "../../src/shuttle_core/src/common/csv_utils.h"
#include "../../src/shuttle_core/src/common/time_utils.h"

static int g_failures = 0;

#define CHECK_TRUE(condition)                                                   \
    do                                                                          \
    {                                                                           \
        if (!(condition))                                                       \
        {                                                                       \
            fprintf(stderr, "检查失败: %s, line=%d\n", #condition, __LINE__); \
            ++g_failures;                                                       \
        }                                                                       \
    } while (0)

int main(void)
{
    char csv_line[] = "point,0x01,,42";
    char* fields[6];
    int value = 0;
    long long first_time;
    long long second_time;

    CHECK_TRUE(CsvSplitLine(csv_line, fields, 6) == 4);
    CHECK_TRUE(strcmp(fields[0], "point") == 0);
    CHECK_TRUE(strcmp(fields[1], "0x01") == 0);
    CHECK_TRUE(fields[2][0] == '\0');
    CHECK_TRUE(strcmp(fields[3], "42") == 0);

    CHECK_TRUE(CsvParseInt("123", &value) && value == 123);
    CHECK_TRUE(CsvParseInt("-90", &value) && value == -90);
    CHECK_TRUE(CsvParseInt("0x01", &value) && value == 1);
    CHECK_TRUE(!CsvParseInt("", &value));
    CHECK_TRUE(!CsvParseInt("12x", &value));
    CHECK_TRUE(!CsvParseInt("999999999999999999999", &value));

    first_time = GetMonotonicTimeMs();
    second_time = GetMonotonicTimeMs();
    CHECK_TRUE(first_time >= 0);
    CHECK_TRUE(second_time >= first_time);

    if (g_failures == 0)
        printf("common_utils_test: PASS\n");
    return g_failures == 0 ? 0 : 1;
}
