#ifndef TIME_UTILS_H
#define TIME_UTILS_H

#ifdef __cplusplus
extern "C" {
#endif

// 返回不受系统时间校准影响的递增毫秒时间，读取失败时返回-1。
long long GetMonotonicTimeMs(void);

#ifdef __cplusplus
}
#endif

#endif // TIME_UTILS_H
