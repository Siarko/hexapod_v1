#include "systemStats.h"
#include <Arduino.h>
#include <WiFi.h>
#include <atomic>
#include <esp_freertos_hooks.h>
#include <esp_heap_caps.h>
#include <xtensa/core-macros.h>
#include "../blackbox/blackbox.h"
#include "../web/websocket.h"

namespace SystemStats {

    /** Below the black box writer (2); core 0, away from the control loop */
    static const UBaseType_t PRIORITY = 1;
    static const uint32_t STACK = 3072;
    static const uint32_t PERIOD_MS = 1000;
    /** The tasks whose stack is watched, as FreeRTOS names them (Blackbox::System.stackFree, then stackFreeImu) */
    static const int TASK_COUNT = 5;
    static const char* const TASKS[TASK_COUNT] = {"loopTask", "WebThread", "Blackbox", "async_tcp", "Imu"};

    static uint32_t lastCcount[2];
    static std::atomic<uint32_t> idleCycles[2];
    static std::atomic<uint32_t> loopMaxUs(0);
    static std::atomic<uint32_t> overruns(0);
    /** The last record's idle shares and largest block, for robotState (read from the control loop) */
    static std::atomic<uint16_t> lastIdle[2] = {{1000}, {1000}};
    static std::atomic<uint32_t> lastLargest(0);
    static std::atomic<uint32_t> lastFree(0xFFFFFFFF);
    /** Each watched task's least free stack, bytes (0xFFFF = no such task) - measured every second */
    static std::atomic<uint16_t> lastStack[TASK_COUNT] = {{0xFFFF}, {0xFFFF}, {0xFFFF}, {0xFFFF}, {0xFFFF}};

    /** On its own core only (the cycle counter is per core); false: the idle task loops instead of sleeping */
    static bool idleHook(int core){
        uint32_t now = XTHAL_GET_CCOUNT();
        uint32_t gap = now - lastCcount[core];
        lastCcount[core] = now;
        if(gap < IDLE_GAP_CYCLES){
            idleCycles[core] += gap;
        }
        return false;
    }

    static bool idle0(){
        return idleHook(0);
    }

    static bool idle1(){
        return idleHook(1);
    }

    void noteTick(uint32_t workUs, uint32_t overrunCount){
        uint32_t seen = loopMaxUs.load();
        while(workUs > seen && !loopMaxUs.compare_exchange_weak(seen, workUs)){
        }
        overruns = overrunCount;
    }

    static void task(void*){
        static TaskHandle_t handles[TASK_COUNT] = {};
        TickType_t wake = xTaskGetTickCount();
        uint32_t lastUs = micros();
        for(;;){
            vTaskDelayUntil(&wake, pdMS_TO_TICKS(PERIOD_MS));
            uint32_t now = micros();
            uint64_t periodCycles = (uint64_t)(now - lastUs) * getCpuFrequencyMhz();
            lastUs = now;
            Blackbox::System s;
            s.ms = millis();
            s.idle[0] = idlePermille(idleCycles[0].exchange(0), periodCycles);
            s.idle[1] = idlePermille(idleCycles[1].exchange(0), periodCycles);
            lastIdle[0] = s.idle[0];
            lastIdle[1] = s.idle[1];
            lastLargest = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
            lastFree = heap_caps_get_free_size(MALLOC_CAP_8BIT);
            s.loopMaxUs = (uint16_t)min(loopMaxUs.exchange(0), (uint32_t)65535);
            for(int i = 0; i < TASK_COUNT; i++){
                if(handles[i] == nullptr){
                    handles[i] = xTaskGetHandle(TASKS[i]);
                }
                lastStack[i] = handles[i] != nullptr
                    ? (uint16_t)min(uxTaskGetStackHighWaterMark(handles[i]), (UBaseType_t)65534) : 0xFFFF;
            }
            if(!Blackbox::isStarted()){
                continue;   // measured anyway: the first record covers one second
            }
            s.controller = controllerCode(Websocket::controllerName());
            s.wifiClients = WiFi.softAPgetStationNum();   // uint8_t already
            s.heapFree = heap_caps_get_free_size(MALLOC_CAP_8BIT);
            s.heapMin = heap_caps_get_minimum_free_size(MALLOC_CAP_8BIT);
            s.heapLargest = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
            for(int i = 0; i < TASK_COUNT; i++){
                uint16_t free = lastStack[i];
                if(i < 4){
                    s.stackFree[i] = free;
                }else{
                    s.stackFreeImu = free;
                }
            }
            uint32_t writeMs, flushMs;
            Blackbox::slowest(writeMs, flushMs);
            s.sdWriteMaxMs = (uint16_t)min(writeMs, (uint32_t)65535);
            s.sdFlushMaxMs = (uint16_t)min(flushMs, (uint32_t)65535);
            Blackbox::Status status = Blackbox::status();
            s.queueMax = (uint16_t)min(status.queueMax, (uint32_t)65535);
            s.dropped = status.dropped;
            s.overruns = overruns;
            Blackbox::log(&s);
        }
    }

    void begin(){
        esp_register_freertos_idle_hook_for_cpu(idle0, 0);
        esp_register_freertos_idle_hook_for_cpu(idle1, 1);
        xTaskCreatePinnedToCore(task, "SystemStats", STACK, nullptr, PRIORITY, nullptr, 0);
    }

    uint16_t idleNow(int core){
        return lastIdle[core & 1];
    }

    namespace {
        // written by the failing allocation's context (any task, maybe an ISR): plain stores of 32-bit words
        volatile uint32_t failCount = 0, failBiggest = 0, failLastSize = 0, failLastCaps = 0;

        void IRAM_ATTR onAllocFailed(size_t size, uint32_t caps, const char*){
            failLastSize = size;
            failLastCaps = caps;
            if(size > failBiggest){
                failBiggest = size;
            }
            failCount = failCount + 1;
        }
    }

    void watchAllocations(){
        heap_caps_register_failed_alloc_callback(onAllocFailed);
    }

    AllocFailures allocFailures(){
        AllocFailures f;
        f.count = failCount;
        f.biggest = failBiggest;
        f.lastSize = failLastSize;
        f.lastCaps = failLastCaps;
        return f;
    }

    uint16_t stackFreeNow(int task){
        return task >= 0 && task < TASK_COUNT ? lastStack[task].load() : 0xFFFF;
    }

    uint32_t heapLargestNow(){
        return lastLargest;
    }

    uint32_t heapFreeNow(){
        return lastFree;
    }
}
