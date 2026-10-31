#ifndef MEM_REPORT_H2S_H
#define MEM_REPORT_H2S_H

#include <stddef.h>
#include <stdint.h>

/*
 * What each step of the start took from the heap (docs/firmware.md Memory): mark() after a step stores the 8-bit free
 * heap; a step's cost = the free heap before it - after it. The setup's steps and the web task's (the Wi-Fi, the
 * server, mDNS) - printed once the link is up (MEM -> boot: ...), and the memReport message (robot.py memreport, the
 * memory tests' benchmark).
 */
namespace MemReport {
    const int STEPS = 28;

    /** After a step (name: a string literal) - from setup() or the web task */
    void mark(const char* step);
    /** The steps on the serial log, one line */
    void print();
    /** {type:"memReport", data:{steps:[{name, freeB, costB}], staticB:{data, bss}}} */
    size_t json(char* out, size_t size);
}

#endif
