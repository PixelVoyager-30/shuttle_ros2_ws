#include "time_utils.h"

#include <time.h>

// 使用单调时钟统一支持通信超时、移动超时和同步时间统计。
long long GetMonotonicTimeMs(void)
{
    struct timespec now;

    if (clock_gettime(CLOCK_MONOTONIC, &now) != 0)
        return -1;

    return (long long)now.tv_sec * 1000LL + now.tv_nsec / 1000000LL;
}
