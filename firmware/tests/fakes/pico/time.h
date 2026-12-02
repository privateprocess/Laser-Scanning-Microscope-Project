#pragma once
#include "stdlib.h"

// Repeating timers: the test fires the callback as the fake clock passes
// each due time (see scan_test.cpp).
struct alarm_pool_t;
struct repeating_timer;
typedef struct repeating_timer repeating_timer_t;
typedef bool (*repeating_timer_callback_t)(repeating_timer_t* timer);
struct repeating_timer {
    int64_t delay_us;
    void* user_data;
    repeating_timer_callback_t callback;
};
alarm_pool_t* alarm_pool_create_with_unused_hardware_alarm(uint max_timers);
bool alarm_pool_add_repeating_timer_us(alarm_pool_t* pool, int64_t delay_us,
                                       repeating_timer_callback_t callback, void* user_data,
                                       repeating_timer_t* out);
