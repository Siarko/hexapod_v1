#ifdef CPU_PROFILE

#include "cpuProfile.h"
#include <Arduino.h>
#include <esp_freertos_hooks.h>
#include <esp_heap_caps.h>
#include <WiFi.h>
#include <atomic>
#include "../blackbox/blackbox.h"
#include "../hardware/sdCard.h"

/** SdCard::fileResponse's reads (CPU_PROFILE builds count them) */
extern std::atomic<uint32_t> diagReadUs, diagReadBytes, diagReads, diagReadMaxUs, diagHeldBack;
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

    /** Reads the start of a big file with several buffer sizes - the SD driver's raw speed */
    static void readBenchmark(){
        static const char* const PATH = "/gait/trace.csv";
        static const size_t SIZES[] = {512, 1024, 1436, 2048, 4096, 8192};
        static const uint32_t TOTAL = 256 * 1024;
        uint8_t* buffer = (uint8_t*)malloc(8192);
        for(size_t size : SIZES){
            File file = SdCard::fs().open(PATH, FILE_READ);
            if(!file || buffer == nullptr){
                Serial.print("PROFILE read benchmark: no file\n");
                break;
            }
            uint32_t began = micros(), slowest = 0, done = 0, reads = 0;
            while(done < TOTAL){
                uint32_t t = micros();
                int n = file.read(buffer, size);
                t = micros() - t;
                if(n <= 0){
                    break;
                }
                slowest = max(slowest, t);
                done += n;
                reads++;
            }
            uint32_t us = micros() - began;
            Serial.printf("PROFILE read %5u B: %u KB in %u ms = %u KB/s, %u us per read, slowest %u us\n",
                          (unsigned)size, (unsigned)(done / 1024), (unsigned)(us / 1000),
                          (unsigned)(done * 1000ull / us), (unsigned)(us / max(reads, 1u)), (unsigned)slowest);
            file.close();
        }
        free(buffer);
    }

    /** Writes like the black box (4 KB blocks, a flush every 64 KB) to a scratch file, then deletes it */
    static void writeBenchmark(){
        static const char* const PATH = "/profile-write.bin";
        static const size_t BLOCK = 4096;
        static const uint32_t TOTAL = 1024 * 1024;
        uint8_t* block = (uint8_t*)malloc(BLOCK);
        File file = SdCard::fs().open(PATH, FILE_WRITE);
        if(!file || block == nullptr){
            Serial.print("PROFILE write benchmark: cannot create the file\n");
            free(block);
            return;
        }
        memset(block, 0x5A, BLOCK);
        uint32_t began = micros(), slowestWrite = 0, slowestFlush = 0, done = 0;
        bool ok = true;
        while(done < TOTAL && ok){
            uint32_t t = micros();
            ok = file.write(block, BLOCK) == BLOCK;
            slowestWrite = max(slowestWrite, (uint32_t)(micros() - t));
            done += BLOCK;
            if(done % (64 * 1024) == 0){
                t = micros();
                file.flush();
                slowestFlush = max(slowestFlush, (uint32_t)(micros() - t));
            }
        }
        file.close();
        uint32_t us = micros() - began;
        SdCard::fs().remove(PATH);
        free(block);
        Serial.printf("PROFILE write %s: %u KB in %u ms = %u KB/s, slowest write %u us, flush %u us\n",
                      ok ? "ok" : "FAILED", (unsigned)(done / 1024), (unsigned)(us / 1000),
                      (unsigned)(done * 1000ull / us), (unsigned)slowestWrite, (unsigned)slowestFlush);
    }

    static void reportTask(void*){
        TickType_t wake = xTaskGetTickCount();
        for(;;){
            vTaskDelayUntil(&wake, pdMS_TO_TICKS(1000));
            uint32_t writeMs, flushMs;
            Blackbox::slowest(writeMs, flushMs);
            Serial.printf("PROFILE idle0 %u idle1 %u bbWrite %u bbFlush %u heap %u minHeap %u block %u sta %u q %d"
                          " reads %u KB %u readMs %u maxUs %u heldBack %u\n",
                          (unsigned)idle[0].exchange(0), (unsigned)idle[1].exchange(0), (unsigned)writeMs,
                          (unsigned)flushMs, (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT),
                          (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_8BIT),
                          (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT),
                          (unsigned)WiFi.softAPgetStationNum(), asyncTcpQueueSize ? (int)asyncTcpQueueSize() : -1,
                          (unsigned)diagReads.exchange(0),
                          (unsigned)(diagReadBytes.exchange(0) / 1024), (unsigned)(diagReadUs.exchange(0) / 1000),
                          (unsigned)diagReadMaxUs.exchange(0), (unsigned)diagHeldBack.exchange(0));
        }
    }

    void begin(){
        // at boot, before anything records: the card read, remounted (the black box's path after a write error),
        // written like the black box
        readBenchmark();
        SdCard::Remount result = SdCard::remount(Blackbox::SD_SPI_HZ);
        Serial.printf("PROFILE remount test: %s\n", result == SdCard::REMOUNTED ? "remounted"
                      : result == SdCard::BUSY ? "busy" : "FAILED");
        writeBenchmark();
        esp_register_freertos_idle_hook_for_cpu(idle0, 0);
        esp_register_freertos_idle_hook_for_cpu(idle1, 1);
        xTaskCreatePinnedToCore(reportTask, "CpuProfile", 3000, nullptr, 2, nullptr, 0);
    }
}

#endif
