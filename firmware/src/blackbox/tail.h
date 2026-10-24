#ifndef BLACKBOX_TAIL_H2S_H
#define BLACKBOX_TAIL_H2S_H

#include <stdint.h>
#include <string.h>
#include "record.h"

/*
 * The last records before a reset, in RTC memory (blackbox.cpp): the SD card gets them only every second,
 * a reset (brownout, watchdog, panic) loses that much - exactly the moment of interest. RTC memory survives
 * a reset (not a power loss: then the checksum fails and the tail is ignored). After the next boot the
 * records the file is missing are appended to the previous session's file. No Arduino dependencies, unit
 * tested on the host.
 */
namespace Blackbox {

    /** 56 records = the last ~1.1 s at 50 Hz, 5.3 KB of the 8 KB RTC slow memory (64 x 80 B before format 4) */
    const int TAIL_RECORDS = 56;
    /** "HBT2" since format 4 (96 B records): a tail left by older firmware ("HBT1") is not taken */
    const uint32_t TAIL_MAGIC = 0x48425432;

    struct Tail{
        uint32_t magic;
        uint32_t session;       // the file these records belong to (0 = not created yet)
        uint32_t next;          // where the next record goes
        uint32_t count;         // valid records, at most TAIL_RECORDS
        uint32_t check;         // over the four above - garbage after a power loss fails it
        uint8_t records[TAIL_RECORDS][RECORD_SIZE];
    };

    inline uint32_t tailCheck(const Tail& t){
        return (t.magic * 2654435761u) ^ (t.session * 40503u) ^ (t.next << 16) ^ t.count ^ 0x5bd1e995u;
    }

    inline void tailReset(Tail& t, uint32_t session){
        t.magic = TAIL_MAGIC;
        t.session = session;
        t.next = 0;
        t.count = 0;
        t.check = tailCheck(t);
    }

    inline bool tailValid(const Tail& t){
        return t.magic == TAIL_MAGIC && t.check == tailCheck(t) && t.next < (uint32_t)TAIL_RECORDS
            && t.count <= (uint32_t)TAIL_RECORDS;
    }

    inline void tailAdd(Tail& t, const void* record){
        memcpy(t.records[t.next], record, RECORD_SIZE);
        t.next = (t.next + 1) % TAIL_RECORDS;
        if(t.count < (uint32_t)TAIL_RECORDS){
            t.count++;
        }
        t.check = tailCheck(t);
    }

    /** The k-th record of the tail, oldest first */
    inline const uint8_t* tailAt(const Tail& t, int k){
        int first = ((int)t.next - (int)t.count + TAIL_RECORDS) % TAIL_RECORDS;
        return t.records[(first + k) % TAIL_RECORDS];
    }

    inline uint32_t recordMs(const uint8_t* record){
        uint32_t ms;
        memcpy(&ms, record + 4, sizeof(ms));   // Tick.ms and Event.ms are both at offset 4
        return ms;
    }

    /**
     * Which tail records the file does not have yet: after the one equal to the file's last record, or (not
     * found) those newer than it. @param last the file's last complete record, nullptr if it has none
     * @return the index (oldest first) of the first record to append; count = nothing to append
     */
    inline int tailMissingFrom(const Tail& t, const uint8_t* last){
        int count = (int)t.count;
        if(last == nullptr){
            return 0;
        }
        for(int k = count - 1; k >= 0; k--){
            if(memcmp(tailAt(t, k), last, RECORD_SIZE) == 0){
                return k + 1;
            }
        }
        uint32_t lastMs = recordMs(last);
        for(int k = 0; k < count; k++){
            if((int32_t)(recordMs(tailAt(t, k)) - lastMs) > 0){
                return k;
            }
        }
        return count;
    }
}

#endif
