#ifdef CPU_PROFILE

#include "cpuProfile.h"
#include <Arduino.h>
#include <esp_freertos_hooks.h>
#include <esp_heap_caps.h>
#include <WiFi.h>
#include <atomic>
#include "../blackbox/blackbox.h"

/** SdCard::fileResponse's reads (CPU_PROFILE builds count them) */
extern std::atomic<uint32_t> diagReadUs, diagReadBytes, diagReads, diagReadMaxUs;
/**
 * AsyncTCP's event queue length - not in the library: to see it, add to .pio/libdeps/cpu-profile/AsyncTCP/src/AsyncTCP.cpp
 * after `_async_queue`: size_t asyncTcpQueueSize() { return _async_queue.size(); }   (-1 without it)
 */
size_t asyncTcpQueueSize() __attribute__((weak));

namespace CpuProfile {

    static std::atomic<uint32_t> idle[2];

    /** false: the idle task must not sleep (waiti) - it keeps looping, every loop counted */
    static bool idle0(){
        idle[0]++;
        return false;
    }

    static bool idle1(){
        idle[1]++;
        return false;
    }

    static void reportTask(void*){
        TickType_t wake = xTaskGetTickCount();
        for(;;){
            vTaskDelayUntil(&wake, pdMS_TO_TICKS(1000));
            uint32_t writeMs, flushMs;
            Blackbox::slowest(writeMs, flushMs);
            Serial.printf("PROFILE idle0 %u idle1 %u bbWrite %u bbFlush %u heap %u minHeap %u block %u sta %u q %d"
                          " reads %u KB %u readMs %u maxUs %u\n",
                          (unsigned)idle[0].exchange(0), (unsigned)idle[1].exchange(0), (unsigned)writeMs,
                          (unsigned)flushMs, (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT),
                          (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_8BIT),
                          (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT),
                          (unsigned)WiFi.softAPgetStationNum(), asyncTcpQueueSize ? (int)asyncTcpQueueSize() : -1,
                          (unsigned)diagReads.exchange(0),
                          (unsigned)(diagReadBytes.exchange(0) / 1024), (unsigned)(diagReadUs.exchange(0) / 1000),
                          (unsigned)diagReadMaxUs.exchange(0));
        }
    }

    void begin(){
        esp_register_freertos_idle_hook_for_cpu(idle0, 0);
        esp_register_freertos_idle_hook_for_cpu(idle1, 1);
        xTaskCreatePinnedToCore(reportTask, "CpuProfile", 3000, nullptr, 2, nullptr, 0);
    }
}

#endif
