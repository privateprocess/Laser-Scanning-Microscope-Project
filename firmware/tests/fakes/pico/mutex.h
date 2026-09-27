#pragma once
#include <mutex>
struct mutex_t { std::mutex value; };
inline void mutex_init(mutex_t*) {}
inline void mutex_enter_blocking(mutex_t* mutex) { mutex->value.lock(); }
inline void mutex_exit(mutex_t* mutex) { mutex->value.unlock(); }
