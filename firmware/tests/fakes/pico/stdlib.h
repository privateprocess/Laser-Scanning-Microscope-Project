#pragma once
#include <cstdint>
using uint = unsigned;
using absolute_time_t = uint64_t;
constexpr absolute_time_t nil_time = 0;
absolute_time_t get_absolute_time();
absolute_time_t delayed_by_us(absolute_time_t origin, uint64_t us);
int64_t absolute_time_diff_us(absolute_time_t from, absolute_time_t to);
bool time_reached(absolute_time_t deadline);
inline uint64_t to_us_since_boot(absolute_time_t t) { return t; }
void sleep_us(uint64_t us);
void busy_wait_us_32(uint32_t us);
void tight_loop_contents();
