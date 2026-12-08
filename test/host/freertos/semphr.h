#pragma once
#include "FreeRTOS.h"
inline HostMutex hostCameraMutex;
inline SemaphoreHandle_t xSemaphoreCreateRecursiveMutex() { return &hostCameraMutex; }
inline BaseType_t xSemaphoreTakeRecursive(SemaphoreHandle_t m,unsigned) {
    ++m->takes; if(++m->depth>m->maxDepth) m->maxDepth=m->depth; return pdTRUE;
}
inline BaseType_t xSemaphoreGiveRecursive(SemaphoreHandle_t m) { --m->depth; return pdTRUE; }
