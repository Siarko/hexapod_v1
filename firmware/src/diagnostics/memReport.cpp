#include "memReport.h"
#include <Arduino.h>
#include <esp_heap_caps.h>

// the linker's symbols: the static data / bss in the internal RAM (the heap starts after them)
extern int _data_start, _data_end, _bss_start, _bss_end;

namespace MemReport {

    namespace {
        portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
        const char* names[STEPS];
        uint32_t freeAfter[STEPS];
        int count = 0;
    }

    void mark(const char* step){
        uint32_t free = heap_caps_get_free_size(MALLOC_CAP_8BIT);
        portENTER_CRITICAL(&lock);
        if(count < STEPS){
            names[count] = step;
            freeAfter[count] = free;
            count++;
        }
        portEXIT_CRITICAL(&lock);
    }

    void print(){
        String line = "MEM -> boot (KB taken):";
        for(int i = 0; i < count; i++){
            char item[48];
            int cost = i == 0 ? 0 : (int)freeAfter[i - 1] - (int)freeAfter[i];
            snprintf(item, sizeof(item), i == 0 ? " %s %.1f free" : " | %s %.1f", names[i],
                     i == 0 ? freeAfter[i] / 1024.0 : cost / 1024.0);
            line += item;
        }
        Serial.printf("%s -> %.1f KB free\n", line.c_str(), count > 0 ? freeAfter[count - 1] / 1024.0 : 0.0);
    }

    size_t json(char* out, size_t size){
        int n = snprintf(out, size, "{\"type\":\"memReport\",\"data\":{\"staticB\":{\"data\":%u,\"bss\":%u},\"steps\":[",
                         (unsigned)((char*)&_data_end - (char*)&_data_start),
                         (unsigned)((char*)&_bss_end - (char*)&_bss_start));
        for(int i = 0; i < count && n > 0 && (size_t)n < size; i++){
            int cost = i == 0 ? 0 : (int)freeAfter[i - 1] - (int)freeAfter[i];
            n += snprintf(out + n, size - n, "%s{\"name\":\"%s\",\"freeB\":%u,\"costB\":%d}", i == 0 ? "" : ",", names[i],
                          (unsigned)freeAfter[i], cost);
        }
        if(n > 0 && (size_t)n < size){
            n += snprintf(out + n, size - n, "]}}");
        }
        return n > 0 && (size_t)n < size ? n : 0;
    }
}
