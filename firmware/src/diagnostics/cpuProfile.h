#ifndef CPU_PROFILE_H2S_H
#define CPU_PROFILE_H2S_H

/*
 * CPU load diagnostics (build env cpu-profile, -D CPU_PROFILE). At boot: SD read speed with several buffer sizes, a
 * remount, a 1 MB write like the black box's (PROFILE read / remount / write lines). Then once a second a serial line
 *   PROFILE idle0 <n> idle1 <n> bbWrite <ms> bbFlush <ms> heap <B> minHeap <B> block <B> sta <n> q <n>
 *           reads <n> KB <n> readMs <ms> maxUs <us> heldBack <n>
 * idleN = how often core N's idle task looped in that second (the idle hooks never let it sleep, so the count is
 * proportional to the core's idle time - compare it with the count in the quiet menu); bbWrite / bbFlush = the
 * black box's slowest block write / flush of the current file; heap = free now, minHeap = the least since boot, block
 * = the largest free block; sta = Wi-Fi clients of the hotspot; q = AsyncTCP's event queue
 * (see cpuProfile.cpp); reads / KB / readMs / maxUs = SdCard::fileResponse's reads in that second (count, data, time
 * spent, the slowest); heldBack = its calls that sent nothing (low heap). Used to compare SD drivers
 * (docs/cleanup.md F-SDSPI).
 */
namespace CpuProfile {
    /** The SD benchmarks, then registers the idle hooks and starts the reporting task (core 0, low priority) */
    void begin();
}

#endif
