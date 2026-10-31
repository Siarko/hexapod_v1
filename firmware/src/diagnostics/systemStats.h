#ifndef SYSTEM_STATS_H2S_H
#define SYSTEM_STATS_H2S_H

#include <stdint.h>
#include <string.h>

/*
 * How the board is doing, once a second into the black box (Blackbox::System, docs/firmware.md "Black box"): free heap
 * (now, the least since boot, the largest block), each core's idle share, the least free stack of the main tasks, the
 * hotspot's clients, who controls the robot, the slowest control tick, the black box's own queue and SD timing.
 *
 * Idle share: an idle hook per core counts the CPU cycles between its calls - the hook returns false, so the idle task
 * keeps looping (never sleeps in waiti; a few mA more - nothing next to the servos); a gap longer than IDLE_GAP_CYCLES
 * means another task ran in between and is not counted.
 */
namespace SystemStats {

    /** A gap between two idle hook calls longer than this (cycles, ~10 us at 240 MHz) was not idle time */
    const uint32_t IDLE_GAP_CYCLES = 2400;

    /** Idle cycles out of all the cycles of a period -> 1/1000 (at most 1000) */
    inline uint16_t idlePermille(uint32_t idleCycles, uint64_t periodCycles){
        if(periodCycles == 0){
            return 0;
        }
        uint64_t p = (uint64_t)idleCycles * 1000 / periodCycles;
        return (uint16_t)(p > 1000 ? 1000 : p);
    }

    /**
     * Who holds the control token (Websocket::controllerName) -> Blackbox::System.controller: 0 none, 1 serial,
     * 2 simulator, 3 app, 4 gamepad (Bluetooth)
     */
    inline uint8_t controllerCode(const char* name){
        return strcmp(name, "serial") == 0 ? 1 : strcmp(name, "simulator") == 0 ? 2 : strcmp(name, "app") == 0 ? 3
             : strcmp(name, "gamepad") == 0 ? 4 : 0;
    }

    /** What failed to be allocated since boot (allocFailures) */
    struct AllocFailures{
        uint32_t count = 0;
        /** The biggest request that failed, bytes */
        uint32_t biggest = 0;
        /** The last one: its size, bytes, and the capabilities asked (MALLOC_CAP_*) */
        uint32_t lastSize = 0;
        uint32_t lastCaps = 0;
    };

    /**
     * setup(), first thing: every failed heap allocation counted (heap_caps_register_failed_alloc_callback) - the most
     * sensitive sign of memory trouble (robotState heapFails, the memory tests: robot.py memtest)
     */
    void watchAllocations();
    AllocFailures allocFailures();

    /** The idle hooks and the 1 Hz task (core 0, low priority) - after Blackbox::begin */
    void begin();
    /** The control loop, at the end of every tick: its work, us, and the overruns since boot */
    void noteTick(uint32_t workUs, uint32_t overruns);
    /** The last second's idle share of a core, 1/1000 (robotState cpu; 1000 until the first second) */
    uint16_t idleNow(int core);
    /** The largest free heap block at the last second, bytes (robotState heapLargestKb) */
    uint32_t heapLargestNow();
    /** The watched tasks (robotState stackFreeB, in this order): loopTask, WebThread, Blackbox, async_tcp, Imu */
    const int STACK_TASKS = 5;
    /** A watched task's least free stack since it started, bytes, as of the last second; 0xFFFF = no such task */
    uint16_t stackFreeNow(int task);
    /** The free heap (MALLOC_CAP_8BIT) at the last second, bytes */
    uint32_t heapFreeNow();
}

#endif
