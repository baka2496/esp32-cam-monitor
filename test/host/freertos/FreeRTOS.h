#pragma once
// Single-threaded host double: records lock depth so tests can prove every camera entry locks.
struct HostMutex { int depth=0; int maxDepth=0; int takes=0; };
using SemaphoreHandle_t = HostMutex*;
constexpr unsigned portMAX_DELAY = 0xffffffffu;
using BaseType_t = int;
constexpr BaseType_t pdTRUE = 1;
