#include "blackbox.h"
#include "retention.h"
#include <Arduino.h>
#include <SD.h>
#include <atomic>
#include <esp_system.h>

namespace Blackbox {

    /** Records the queue holds - 400 x 80 B = 32 KB, ~8 s of ticks: covers the SD card's stalls */
    static const int QUEUE_RECORDS = 400;
    /** Written in blocks of this many bytes (whole sectors) */
    static const int BLOCK = 4096;
    static const uint32_t FLUSH_MS = 1000;
    /** Below the web task (6) and the Wi-Fi / AsyncTCP tasks; core 0, away from the control loop */
    static const UBaseType_t PRIORITY = 2;
    static const uint32_t STACK = 8192;

    static QueueHandle_t queue = nullptr;
    static Header headerTemplate;
    static std::atomic<int> state(NO_CARD);
    static std::atomic<bool> started(false);
    static std::atomic<bool> clockLogged(false);
    static std::atomic<uint32_t> session(0);
    static std::atomic<uint32_t> bytes(0);
    static std::atomic<uint32_t> dropped(0);
    static std::atomic<uint32_t> marks(0);

    static uint8_t block[BLOCK];

    /** Make room (retention.h) and create the next file with its header and the session event */
    static bool openFile(File& file){
        if(!SD.exists(DIRECTORY) && !SD.mkdir(DIRECTORY)){
            Serial.println("BLACKBOX -> can't create /blackbox");
            return false;
        }
        static FileInfo files[MAX_FILES];
        int count = 0;
        File dir = SD.open(DIRECTORY);
        for(File entry = dir.openNextFile(); entry && count < MAX_FILES; entry = dir.openNextFile()){
            uint32_t number;
            if(!entry.isDirectory() && parseName(entry.name(), number)){
                files[count++] = {number, (uint64_t)entry.size()};
            }
            entry.close();
        }
        dir.close();
        static bool remove[MAX_FILES];
        uint64_t total = SD.totalBytes();
        uint64_t freeBytes = total - SD.usedBytes();
        if(chooseDeletions(files, count, freeBytes, total, remove) > 0){
            char path[32];
            for(int i = 0; i < count; i++){
                if(remove[i]){
                    pathOf(files[i].number, path, sizeof(path));
                    SD.remove(path);
                    Serial.printf("BLACKBOX -> removed %s (old)\n", path);
                }
            }
        }
        uint32_t number = nextNumber(files, count);
        char path[32];
        pathOf(number, path, sizeof(path));
        file = SD.open(path, FILE_WRITE);
        if(!file){
            Serial.printf("BLACKBOX -> can't create %s\n", path);
            return false;
        }
        Header header = headerTemplate;
        header.session = number;
        header.startMs = millis();
        Event start = event(EV_SESSION, header.startMs, (int32_t)esp_reset_reason(), (int32_t)header.startMs, header.build);
        if(file.write((const uint8_t*)&header, sizeof(header)) != sizeof(header)
                || file.write((const uint8_t*)&start, sizeof(start)) != sizeof(start)){
            file.close();
            return false;
        }
        file.flush();
        session = number;
        bytes = sizeof(header) + sizeof(start);
        Serial.printf("BLACKBOX -> recording to %s\n", path);
        return true;
    }

    static void fail(File& file, const char* why){
        Serial.printf("BLACKBOX -> %s - recording stopped\n", why);
        if(file){
            file.close();
        }
        state = FAILED;
    }

    static void writerTask(void*){
        File file;
        uint8_t record[RECORD_SIZE];
        int used = 0;
        uint32_t lastFlush = millis();
        for(;;){
            if(state == IDLE && started){
                if(openFile(file)){
                    state = RECORDING;
                    lastFlush = millis();
                }else{
                    fail(file, "no file");
                }
            }
            bool got = xQueueReceive(queue, record, pdMS_TO_TICKS(100)) == pdTRUE;
            if(state != RECORDING){
                continue;   // not started yet (nothing is queued then) or failed: dropped
            }
            if(got){
                int first = BLOCK - used < RECORD_SIZE ? BLOCK - used : RECORD_SIZE;
                memcpy(block + used, record, first);
                used += first;
                if(used == BLOCK){
                    if(file.write(block, BLOCK) != BLOCK){
                        fail(file, "write error (card full or removed?)");
                        continue;
                    }
                    bytes += BLOCK;
                    used = 0;
                    // the rest of a record split at the block end
                    memcpy(block, record + first, RECORD_SIZE - first);
                    used = RECORD_SIZE - first;
                }
            }
            if(millis() - lastFlush >= FLUSH_MS){
                lastFlush = millis();
                if(used > 0){
                    if(file.write(block, used) != (size_t)used){
                        fail(file, "write error (card full or removed?)");
                        continue;
                    }
                    bytes += used;
                    used = 0;
                }
                file.flush();
            }
        }
    }

    void begin(bool card){
        if(!card){
            state = NO_CARD;
            return;
        }
        queue = xQueueCreate(QUEUE_RECORDS, RECORD_SIZE);
        if(queue == nullptr){
            state = FAILED;
            return;
        }
        state = IDLE;
        xTaskCreatePinnedToCore(writerTask, "Blackbox", STACK, nullptr, PRIORITY, nullptr, 0);
    }

    void start(const Header& header){
        if(!started){
            headerTemplate = header;
            started = true;   // the writer reads the header after this
        }
    }

    bool isStarted(){
        return started && (state == IDLE || state == RECORDING);
    }

    void log(const void* record){
        if(!isStarted()){
            return;
        }
        if(xQueueSend(queue, record, 0) != pdTRUE){
            dropped++;
        }
    }

    void logEvent(EventCode code, uint32_t ms, int32_t a, int32_t b, const char* text){
        Event e = event(code, ms, a, b, text);
        log(&e);
    }

    void mark(uint32_t ms, const char* text){
        marks++;
        logEvent(EV_MARK, ms, (int32_t)marks.load(), 0, text);
    }

    void clock(uint32_t ms, int64_t remoteMs){
        if(remoteMs <= 0 || !isStarted() || clockLogged.exchange(true)){
            return;
        }
        logEvent(EV_CLOCK, ms, (int32_t)(remoteMs >> 32), (int32_t)(remoteMs & 0xFFFFFFFF));
    }

    Status status(){
        Status s;
        s.state = (State)state.load();
        s.session = session;
        s.bytes = bytes;
        s.dropped = dropped;
        s.marks = marks;
        return s;
    }

    const char* stateName(State s){
        switch(s){
            case NO_CARD: return "noCard";
            case IDLE: return "idle";
            case RECORDING: return "recording";
            case FAILED: return "failed";
        }
        return "unknown";
    }
}
