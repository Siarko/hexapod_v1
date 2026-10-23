#ifndef CPU_PROFILE_H2S_H
#define CPU_PROFILE_H2S_H

/*
 * CPU load diagnostics (build env cpu-profile, -D CPU_PROFILE): once a second a serial line
 *   PROFILE idle0 <n> idle1 <n> bbWrite <ms> bbFlush <ms> heap <B> minHeap <B> block <B> sta <n> q <n>
 *           reads <n> KB <n> readMs <ms> maxUs <us>
 * idleN = how often core N's idle task looped in that second (the idle hooks never let it sleep, so the count is
 * proportional to the core's idle time - compare it with the count in the quiet menu); bbWrite / bbFlush = the
 * black box's slowest block write / flush of the current file; heap = free now, minHeap = the least since boot, block
 * = the largest free block; sta = Wi-Fi clients of the hotspot; q = AsyncTCP's event queue
 * (see cpuProfile.cpp); reads / KB / readMs / maxUs = SdCard::fileResponse's reads in that second (count, data, time
 * spent, the slowest). Used to compare SD drivers (docs/cleanup.md F-SDSPI).
 */
namespace CpuProfile {
    /** Registers the idle hooks and starts the reporting task (core 0, low priority) */
    void begin();
}

#endif
