#include "blackbox.h"
#include "blockPacker.h"
#include "retention.h"
#include "tail.h"
#include <Arduino.h>
#include <esp_attr.h>
#include <FS.h>
#include <atomic>
#include <esp_system.h>
#include "../hardware/sdCard.h"

namespace Blackbox {

    /**
     * Records the queue holds - 160 x 96 B = 15 KB, ~3 s of ticks: covers the SD card's stalls (the slowest seen: ~0.5
     * s). 336 (6.7 s, 32 KB, always allocated) until 2026-10-31 - the queue now exists only while a session records
     * (start() creates it, the writer frees it after the session's end): the menu has the memory for the web pages
     */
    static const int QUEUE_RECORDS = 160;
    /** Written in blocks of this many bytes (whole sectors) */
    static const int BLOCK = 4096;
    static const uint32_t FLUSH_MS = 1000;
    /** After a write error: the card is remounted and the recording goes on in a new file, tried this often */
    static const uint32_t RETRY_MS = 3000;
    /** Below the web task (6) and the Wi-Fi / AsyncTCP tasks; core 0, away from the control loop */
    static const UBaseType_t PRIORITY = 2;
    /** 8192 until 2026-10-31; opening a file (the directory listed, FatFs) takes ~3.9 KB: at 4096 160 B were left
     * (robotState stackFreeB[2]) */
    static const uint32_t STACK = 6144;
    /** stop()'s marker in the queue (not a record type): the file ends after the records before it */
    static const uint8_t END_OF_SESSION = 0xFF;

    /** Only while a session records (start() .. the writer after the end marker); nullptr otherwise */
    static std::atomic<QueueHandle_t> queue(nullptr);
    /** log() calls using the queue now - the writer deletes it only when none is */
    static std::atomic<int> queueUsers(0);
    static portMUX_TYPE queueLock = portMUX_INITIALIZER_UNLOCKED;
    static Header headerTemplate;
    static std::atomic<int> state(NO_CARD);
    static std::atomic<bool> started(false);
    static std::atomic<bool> clockLogged(false);
    /** Unix ms - millis() from a remote (0 = no clock yet); the header got it (headerClock) */
    static int64_t clockOffset = 0;
    static portMUX_TYPE clockLock = portMUX_INITIALIZER_UNLOCKED;
    static bool headerClock = false;
    /** millis() when the file was created (Header.startMs) */
    static uint32_t sessionStartMs = 0;

    static int64_t clockOffsetNow(){
        portENTER_CRITICAL(&clockLock);
        int64_t offset = clockOffset;
        portEXIT_CRITICAL(&clockLock);
        return offset;
    }

    /** Offset of Header.startUnixMs in the file */
    static const size_t START_UNIX_OFFSET = offsetof(Header, startUnixMs);
    static std::atomic<uint32_t> session(0);
    static std::atomic<uint32_t> bytes(0);
    static std::atomic<uint32_t> dropped(0);
    static std::atomic<uint32_t> marks(0);
    static std::atomic<uint32_t> errors(0);
    static std::atomic<uint32_t> queueMax(0);

    static BlockPacker<BLOCK> packer;

    /** The last records, kept over a reset (tail.h); written by log() from any task - under tailLock */
    RTC_NOINIT_ATTR static Tail rtcTail;
    static portMUX_TYPE tailLock = portMUX_INITIALIZER_UNLOCKED;
    /** The previous boot's tail, copied at begin() for the writer to append (nullptr = none) */
    static Tail* recovered = nullptr;

    /**
     * The previous session's file gets the records it missed before the reset (and an EV_RESET event);
     * a record cut by the reset is padded to a whole one (the decoder skips type 0).
     */
    static void appendTail(const Tail& tail){
        SdCard::Guard guard;
        char path[32];
        pathOf(tail.session, path, sizeof(path));
        File file = SdCard::fs().open(path, FILE_READ);
        if(!file){
            return;
        }
        size_t size = file.size();
        if(size < (size_t)HEADER_SIZE){
            file.close();
            return;
        }
        size_t complete = (size - HEADER_SIZE) / RECORD_SIZE;
        size_t partial = (size - HEADER_SIZE) % RECORD_SIZE;
        uint8_t last[RECORD_SIZE];
        bool haveLast = false;
        // the newest real record (a power loss could leave zeros)
        for(size_t k = complete; k > 0 && k + 3 > complete && !haveLast; k--){
            file.seek(HEADER_SIZE + (k - 1) * RECORD_SIZE);
            haveLast = file.read(last, RECORD_SIZE) == RECORD_SIZE && (last[0] == TICK || last[0] == EVENT);
        }
        file.close();
        int from = tailMissingFrom(tail, haveLast ? last : nullptr);
        file = SdCard::fs().open(path, FILE_APPEND);
        if(!file){
            return;
        }
        if(partial > 0){
            static const uint8_t zeros[RECORD_SIZE] = {};
            file.write(zeros, RECORD_SIZE - partial);
        }
        for(int k = from; k < (int)tail.count; k++){
            file.write(tailAt(tail, k), RECORD_SIZE);
        }
        uint32_t ms = tail.count > 0 ? recordMs(tailAt(tail, tail.count - 1)) : 0;
        Event reset = event(EV_RESET, ms, (int32_t)esp_reset_reason(), (int32_t)tail.count - from, "reset");
        file.write((const uint8_t*)&reset, sizeof(reset));
        file.close();
        Serial.printf("BLACKBOX -> %s: %d records from before the reset appended\n", path, (int)tail.count - from);
    }

    /** Make room (retention.h) and create the next file with its header and the session event */
    static bool openFile(File& file){
        SdCard::Guard guard;   // the retention deletes files, the listing walks the directory
        if(!SdCard::fs().exists(DIRECTORY) && !SdCard::fs().mkdir(DIRECTORY)){
            Serial.print("BLACKBOX -> can't create /blackbox\n");
            return false;
        }
        // the directory's files (4 KB) only while a file is opened
        FileInfo* files = (FileInfo*)malloc(sizeof(FileInfo) * MAX_FILES);
        bool* remove = (bool*)malloc(sizeof(bool) * MAX_FILES);
        if(files == nullptr || remove == nullptr){
            free(files);
            free(remove);
            Serial.print("BLACKBOX -> no memory to list /blackbox\n");
            return false;
        }
        int count = 0;
        File dir = SdCard::fs().open(DIRECTORY);
        for(File entry = dir.openNextFile(); entry && count < MAX_FILES; entry = dir.openNextFile()){
            uint32_t number;
            if(!entry.isDirectory() && parseName(entry.name(), number)){
                files[count++] = {number, (uint64_t)entry.size()};
            }
            entry.close();
        }
        dir.close();
        uint64_t total = SdCard::totalBytes();
        uint64_t freeBytes = total - SdCard::usedBytes();
        if(chooseDeletions(files, count, freeBytes, total, remove) > 0){
            char path[32];
            for(int i = 0; i < count; i++){
                if(remove[i]){
                    pathOf(files[i].number, path, sizeof(path));
                    SdCard::fs().remove(path);
                    Serial.printf("BLACKBOX -> removed %s (old)\n", path);
                }
            }
        }
        uint32_t number = nextNumber(files, count);
        free(files);
        free(remove);
        char path[32];
        pathOf(number, path, sizeof(path));
        file = SdCard::fs().open(path, FILE_WRITE);
        if(!file){
            Serial.printf("BLACKBOX -> can't create %s\n", path);
            return false;
        }
        Header header = headerTemplate;
        header.session = number;
        header.startMs = millis();
        header.recordingId = esp_random() | 1;   // never 0 (= an older file without one)
        sessionStartMs = header.startMs;
        int64_t offset = clockOffsetNow();
        header.startUnixMs = offset != 0 ? header.startMs + offset : 0;
        headerClock = offset != 0;
        clockLogged = false;   // the remote's clock event once per file
        Event start = event(EV_SESSION, header.startMs, (int32_t)esp_reset_reason(), (int32_t)header.startMs, header.build);
        if(file.write((const uint8_t*)&header, sizeof(header)) != sizeof(header)
                || file.write((const uint8_t*)&start, sizeof(start)) != sizeof(start)){
            file.close();
            return false;
        }
        file.flush();
        session = number;
        portENTER_CRITICAL(&tailLock);
        rtcTail.session = number;
        rtcTail.check = tailCheck(rtcTail);
        portEXIT_CRITICAL(&tailLock);
        bytes = sizeof(header) + sizeof(start);
        Serial.printf("BLACKBOX -> recording to %s\n", path);
        return true;
    }

    /** millis() of the last failure - the writer remounts the card RETRY_MS later */
    static uint32_t failedAt = 0;
    /** The file the last failure cut short (0 = none) - the next file says it continues it */
    static uint32_t failedSession = 0;
    /** The slowest block write and flush of the current file, ms (a card busy for long - the SDSPI driver gives up at 5 s) */
    static uint32_t slowestWriteMs = 0;
    static uint32_t slowestFlushMs = 0;

    void slowest(uint32_t& writeMs, uint32_t& flushMs){
        writeMs = slowestWriteMs;
        flushMs = slowestFlushMs;
    }

    static void fail(File& file, const char* why){
        Serial.printf("BLACKBOX -> %s - remounting the card in %u s (slowest write %u ms, flush %u ms)\n", why,
                      (unsigned)(RETRY_MS / 1000), (unsigned)slowestWriteMs, (unsigned)slowestFlushMs);
        if(file){
            file.close();
        }
        errors++;
        failedSession = session;
        failedAt = millis();
        state = FAILED;
    }

    /**
     * After a failure: the card mounted again (the SPI card can get stuck after an error, e.g. a power dip)
     * -> IDLE, the writer opens the next file. Records meanwhile are dropped (log() takes none).
     */
    static void remount(){
        if(millis() - failedAt < RETRY_MS){
            return;
        }
        failedAt = millis();
        switch(SdCard::remount(SD_SPI_HZ)){
            case SdCard::REMOUNTED:
                Serial.print("BLACKBOX -> card mounted again\n");
                state = IDLE;
                break;
            case SdCard::BUSY:
                Serial.print("BLACKBOX -> card busy (a file transfer) - remounting later\n");
                break;
            default:
                Serial.print("BLACKBOX -> card not mounted - trying again\n");
        }
    }

    /** stop()'s marker reached: what is left into the file, closed - nothing of it for a reset to complete */
    static void endSession(File& file){
        int used = packer.used();
        bool ok = used == 0 || file.write(packer.data(), used) == (size_t)used;
        packer.clear();
        if(ok){
            bytes += used;
            file.flush();
        }
        file.close();
        portENTER_CRITICAL(&tailLock);
        tailReset(rtcTail, 0);
        portEXIT_CRITICAL(&tailLock);
        Serial.printf("BLACKBOX -> %05u.hbb closed (%u bytes%s)\n", (unsigned)session.load(), (unsigned)bytes.load(),
                      ok ? "" : ", the last write failed");
        state = IDLE;
    }

    /**
     * After a session's end: the queue freed (nothing records until the next start() creates it). Taken from the
     * shared pointer first, deleted once no log() call is inside it (a log() after that sees nullptr)
     */
    static void releaseQueue(){
        QueueHandle_t q = nullptr;
        portENTER_CRITICAL(&queueLock);
        if(!started){
            q = queue.exchange(nullptr);
        }
        portEXIT_CRITICAL(&queueLock);
        if(q == nullptr){
            return;
        }
        while(queueUsers.load() > 0){
            vTaskDelay(1);
        }
        vQueueDelete(q);
    }

    static void writerTask(void*){
        File file;
        uint8_t record[RECORD_SIZE];
        uint32_t lastFlush = millis();
        if(recovered != nullptr){
            appendTail(*recovered);
            free(recovered);
            recovered = nullptr;
        }
        for(;;){
            if(state == FAILED && started){
                remount();
            }
            if(state == IDLE && started){
                packer.clear();
                slowestWriteMs = slowestFlushMs = 0;
                if(openFile(file)){
                    state = RECORDING;
                    lastFlush = millis();
                    if(failedSession != 0){
                        char text[64];
                        snprintf(text, sizeof(text), "continues %05u.hbb after a write error", (unsigned)failedSession);
                        Event e = event(EV_TEXT, millis(), (int32_t)failedSession, (int32_t)errors.load(), text);
                        packer.add(&e, sizeof(e));
                    }
                }else{
                    fail(file, "no file");
                }
            }
            QueueHandle_t q = queue.load();   // only this task deletes it
            if(q == nullptr){
                vTaskDelay(pdMS_TO_TICKS(100));   // no session
                continue;
            }
            bool got = xQueueReceive(q, record, pdMS_TO_TICKS(100)) == pdTRUE;
            if(got && record[0] == END_OF_SESSION){
                if(state == RECORDING){
                    endSession(file);
                }
                releaseQueue();
                continue;
            }
            if(state != RECORDING){
                continue;   // not started yet or failed: dropped (none queued since)
            }
            if(got && packer.add(record, RECORD_SIZE)){
                uint32_t began = millis();
                size_t written = file.write(packer.data(), BLOCK);
                slowestWriteMs = max(slowestWriteMs, (uint32_t)(millis() - began));
                if(written != BLOCK){
                    packer.clear();
                    fail(file, "write error (card full or removed?)");
                    continue;
                }
                bytes += BLOCK;
                packer.carry();   // the rest of a record split at the block end
            }
            if(millis() - lastFlush >= FLUSH_MS){
                lastFlush = millis();
                // the remote's clock came after the file was created: the start time into the header
                int64_t offset = clockOffsetNow();
                if(!headerClock && offset != 0){
                    headerClock = true;
                    int64_t startUnix = sessionStartMs + offset;
                    size_t position = file.position();
                    file.seek(START_UNIX_OFFSET);
                    file.write((const uint8_t*)&startUnix, sizeof(startUnix));
                    file.seek(position);
                }
                int used = packer.used();
                if(used > 0){
                    if(file.write(packer.data(), used) != (size_t)used){
                        packer.clear();
                        fail(file, "write error (card full or removed?)");
                        continue;
                    }
                    bytes += used;
                    packer.clear();
                }
                uint32_t began = millis();
                file.flush();
                slowestFlushMs = max(slowestFlushMs, (uint32_t)(millis() - began));
                // Arduino's flush() ignores fsync's result: a failed sync left the file's size on the card
                // behind while the writes still "succeeded" (2026-10-20: stuck at 7 s of 26) - check the size
                size_t onCard = file.size();
                if(onCard != bytes){
                    char why[64];
                    snprintf(why, sizeof(why), "sync failed (%u of %u bytes on the card)", (unsigned)onCard, (unsigned)bytes.load());
                    fail(file, why);
                }
            }
        }
    }

    void begin(bool card){
        // the previous boot's last records - the writer appends them to its file
        if(card && tailValid(rtcTail) && rtcTail.session != 0 && rtcTail.count > 0){
            recovered = (Tail*)malloc(sizeof(Tail));
            if(recovered != nullptr){
                memcpy(recovered, &rtcTail, sizeof(Tail));
            }
        }
        tailReset(rtcTail, 0);
        if(!card){
            state = NO_CARD;
            return;
        }
        state = IDLE;   // the queue comes with the first session (start())
        xTaskCreatePinnedToCore(writerTask, "Blackbox", STACK, nullptr, PRIORITY, nullptr, 0);
    }

    /**
     * EV_LINK events while no session records (the menu): the last HELD_MAX, written at the start of the next session -
     * the phone joins and connects before walk mode is picked, a dropped link later needs them (review 2026-10-25)
     */
    static const int HELD_MAX = 8;
    static Event held[HELD_MAX];
    static int heldCount = 0, heldNext = 0;
    static portMUX_TYPE heldLock = portMUX_INITIALIZER_UNLOCKED;

    void start(const Header& header){
        if(!started){
            if(state == NO_CARD){
                return;
            }
            // the session's queue (the previous one may still be there: the writer frees it after its end marker)
            QueueHandle_t created = nullptr;
            if(queue.load() == nullptr){
                created = xQueueCreate(QUEUE_RECORDS, RECORD_SIZE);
                if(created == nullptr){
                    Serial.printf("BLACKBOX -> no memory for the queue (%u B) - not recording\n",
                                  (unsigned)(QUEUE_RECORDS * RECORD_SIZE));
                    return;
                }
            }
            headerTemplate = header;
            portENTER_CRITICAL(&queueLock);
            if(created != nullptr){
                if(queue.load() == nullptr){
                    queue = created;
                    created = nullptr;
                }
            }
            started = true;   // the writer reads the header after this; it keeps the queue now
            portEXIT_CRITICAL(&queueLock);
            if(created != nullptr){
                vQueueDelete(created);   // another one appeared meanwhile (can't: only the loop starts)
            }
            // the held link events, oldest first (one at a time: a record is ~100 B of the loop's stack)
            portENTER_CRITICAL(&heldLock);
            int count = heldCount, first = (heldNext - heldCount + HELD_MAX) % HELD_MAX;
            heldCount = 0;
            portEXIT_CRITICAL(&heldLock);
            for(int k = 0; k < count; k++){
                Event e;
                portENTER_CRITICAL(&heldLock);
                e = held[(first + k) % HELD_MAX];
                portEXIT_CRITICAL(&heldLock);
                log(&e);
            }
        }
    }

    bool stop(){
        if(!started){
            return true;
        }
        uint8_t marker[RECORD_SIZE] = {END_OF_SESSION};
        QueueHandle_t q = queue.load();   // the writer frees it only after this marker
        if(q != nullptr && xQueueSend(q, marker, 0) != pdTRUE){
            return false;
        }
        started = false;   // log() takes nothing more; the writer closes the file at the marker
        return true;
    }

    bool isStarted(){
        return started && (state == IDLE || state == RECORDING);
    }

    void log(const void* record){
        if(!isStarted()){
            if(started && state == FAILED){
                dropped++;   // lost while the card is remounted - counted like a full queue
            }
            return;
        }
        queueUsers++;   // before the pointer is read: the writer deletes the queue only with no user inside
        QueueHandle_t q = queue.load();
        if(q != nullptr && started){
            if(xQueueSend(q, record, 0) != pdTRUE){
                dropped++;
            }
            uint32_t waiting = uxQueueMessagesWaiting(q), seen = queueMax.load();
            while(waiting > seen && !queueMax.compare_exchange_weak(seen, waiting)){
            }
        }
        queueUsers--;
        portENTER_CRITICAL(&tailLock);
        tailAdd(rtcTail, record);
        portEXIT_CRITICAL(&tailLock);
    }

    static EventListener eventListener = nullptr;

    void setEventListener(EventListener listener){
        eventListener = listener;
    }

    void logEvent(EventCode code, uint32_t ms, int32_t a, int32_t b, const char* text){
        Event e = event(code, ms, a, b, text);
        if(eventListener != nullptr){
            eventListener(e);
        }
        if(code == EV_LINK && !isStarted()){
            portENTER_CRITICAL(&heldLock);
            held[heldNext] = e;
            heldNext = (heldNext + 1) % HELD_MAX;
            if(heldCount < HELD_MAX){
                heldCount++;
            }
            portEXIT_CRITICAL(&heldLock);
            return;
        }
        log(&e);
    }

    void mark(uint32_t ms, const char* text){
        marks++;
        logEvent(EV_MARK, ms, (int32_t)marks.load(), 0, text);
    }

    void clock(uint32_t ms, int64_t remoteMs){
        // a plausible Unix time (after 2020): 0 or a counter from an odd remote is not a clock
        if(remoteMs < 1577836800000LL){
            return;
        }
        portENTER_CRITICAL(&clockLock);
        clockOffset = remoteMs - ms;
        portEXIT_CRITICAL(&clockLock);
        if(!isStarted() || clockLogged.exchange(true)){
            return;
        }
        logEvent(EV_CLOCK, ms, (int32_t)(remoteMs >> 32), (int32_t)(remoteMs & 0xFFFFFFFF));
    }

    bool isRecordingPath(const char* path){
        // RECORDING after stop() too: the writer is still finishing the file
        if(session == 0 || !(state == RECORDING || (started && state == IDLE))){
            return false;
        }
        char current[32];
        pathOf(session, current, sizeof(current));
        return strcasecmp(path, current) == 0;   // FAT ignores the case
    }

    String listJson(){
        SdCard::Guard guard;
        String json = "[";
        File dir = SdCard::fs().open(DIRECTORY);
        if(!dir || !dir.isDirectory()){
            return "[]";
        }
        bool first = true;
        uint32_t current = session;
        for(File entry = dir.openNextFile(); entry; entry = dir.openNextFile()){
            uint32_t number;
            if(entry.isDirectory() || !parseName(entry.name(), number)){
                entry.close();
                continue;
            }
            size_t size = entry.size();
            Header header;
            int64_t start = 0;
            uint32_t id = 0;
            double seconds = 0;
            if(size >= (size_t)HEADER_SIZE && entry.read((uint8_t*)&header, sizeof(header)) == sizeof(header)
                    && memcmp(header.magic, MAGIC, sizeof(MAGIC)) == 0){
                start = header.startUnixMs;
                id = header.recordingId;
                // older recordings: 80 B records (format 1-3)
                size_t recordSize = header.recordSize == RECORD_SIZE_V3 ? RECORD_SIZE_V3 : RECORD_SIZE;
                size_t records = (size - HEADER_SIZE) / recordSize;
                uint8_t last[RECORD_SIZE];
                if(records > 0 && entry.seek(HEADER_SIZE + (records - 1) * recordSize)
                        && entry.read(last, recordSize) == recordSize){
                    seconds = (int32_t)(recordMs(last) - header.startMs) / 1000.0;
                }
            }
            entry.close();
            char item[160];
            snprintf(item, sizeof(item), "%s{\"name\":\"%05u.hbb\",\"size\":%u,\"start\":%lld,\"seconds\":%.1f,\"id\":%u,\"recording\":%s}",
                     first ? "" : ",", (unsigned)number, (unsigned)size, (long long)start, seconds, (unsigned)id,
                     number == current && state == RECORDING ? "true" : "false");
            json += item;
            first = false;
        }
        dir.close();
        return json + "]";
    }

    Status status(){
        Status s;
        s.state = (State)state.load();
        s.session = session;
        s.bytes = bytes;
        s.dropped = dropped;
        s.marks = marks;
        s.errors = errors;
        s.queueMax = queueMax;
        return s;
    }
}
