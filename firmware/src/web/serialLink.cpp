#include "serialLink.h"
#include <FS.h>
#include "websocket.h"
#include "sdPath.h"
#include "../blackbox/blackbox.h"
#include "../hardware/sdCard.h"
#include "sdFiles.h"
#include "serialUpload.h"
#include <ArduinoJson.h>
#include <Wire.h>
#include "../hardware/boardConfig.h"

namespace SerialLink {

    /** A message line: a manualPose is ~130 characters, a controlUpdate ~150 */
    static const size_t LINE_SIZE = 1024;
    /** Raw bytes per FILE line (256 base64 characters) */
    static const size_t FILE_CHUNK = 192;

    static char line[LINE_SIZE];
    static size_t lineLength = 0;
    static bool lineTooLong = false;
    static volatile bool active = false;
    static volatile uint32_t droppedLines = 0;

    /** A file going out: open while sending */
    static File sending;
    static uint32_t sentBytes = 0;
    static uint32_t crc = 0;

    static size_t base64(const uint8_t* in, size_t length, char* out){
        static const char* TABLE = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
        size_t n = 0;
        for(size_t i = 0; i < length; i += 3){
            uint32_t v = (uint32_t)in[i] << 16;
            if(i + 1 < length){
                v |= (uint32_t)in[i + 1] << 8;
            }
            if(i + 2 < length){
                v |= in[i + 2];
            }
            out[n++] = TABLE[(v >> 18) & 63];
            out[n++] = TABLE[(v >> 12) & 63];
            out[n++] = i + 1 < length ? TABLE[(v >> 6) & 63] : '=';
            out[n++] = i + 2 < length ? TABLE[v & 63] : '=';
        }
        out[n] = 0;
        return n;
    }

    bool isActive(){
        return active;
    }

    uint32_t dropped(){
        return droppedLines;
    }

    static bool room(size_t length){
        if((size_t)Serial.availableForWrite() < length){
            droppedLines++;
            return false;
        }
        return true;
    }

    /** One frame = one Serial.write: whole lines never mix with another task's output (each write is atomic) */
    static char frame[TX_BUFFER];

    bool sendJson(const char* json, size_t length){
        if(!active || sending){
            return false;
        }
        if(length + 6 > sizeof(frame)){
            droppedLines++;
            return false;
        }
        // the web task (robotState, telemetry) and AsyncTCP (tokenInfo) share the frame buffer
        static SemaphoreHandle_t lock = xSemaphoreCreateMutex();
        xSemaphoreTake(lock, portMAX_DELAY);
        bool sent = room(length + 6);
        if(sent){
            memcpy(frame, "JSON:", 5);
            memcpy(frame + 5, json, length);
            frame[5 + length] = '\n';
            Serial.write((const uint8_t*)frame, length + 6);
        }
        xSemaphoreGive(lock);
        return sent;
    }

    /**
     * Lines of a file per poll: the web task polls every ~11 ms, 12 lines (3 KB) keep the 92 KB/s line busy. Not "as
     * many as availableForWrite allows": it never drops (the core's write waits for room instead), so the whole file
     * went out in one call - the web task blocked for the transfer, no message read (a fileCancel came after the
     * end), no robotState (2026-10-23)
     */
    static const int FILE_LINES_PER_POLL = 12;

    /** The next parts of the file going out */
    static void sendFile(){
        static uint8_t chunk[FILE_CHUNK];
        // "FILE:" + base64 + "\n" in one buffer, one write (web task only)
        static char text[5 + FILE_CHUNK / 3 * 4 + 8] = "FILE:";
        for(int lines = 0; sending && lines < FILE_LINES_PER_POLL; lines++){
            int n = sending.read(chunk, FILE_CHUNK);
            if(n <= 0){
                char end[48];
                snprintf(end, sizeof(end), "FILE:END %u %08x\n", (unsigned)sentBytes, (unsigned)crc);
                Serial.print(end);
                sending.close();
                SdCard::streamClosed();
                return;
            }
            crc = SerialUpload::crc32Update(crc, chunk, n);
            sentBytes += n;
            size_t length = 5 + base64(chunk, n, text + 5);
            text[length++] = '\n';
            Serial.write((const uint8_t*)text, length);
        }
    }

    /** A file coming in (filePut .. filePutEnd): written to <path>.part */
    static File receiving;
    static String receivingPath;
    static SerialUpload::State upload;

    /** An answer asked for: "JSON:" + doc + "\n" in one write (may wait for room in the TX buffer) */
    static void answer(const JsonDocument& doc){
        String text = "JSON:";
        serializeJson(doc, text);
        text += '\n';
        Serial.write((const uint8_t*)text.c_str(), text.length());
    }

    /** {"type":"fileResult","data":{"op":..,"path":..,"ok":..,"error":..}} */
    static void fileResult(const char* op, const String& path, SdFiles::Outcome outcome){
        StaticJsonDocument<JSON_OBJECT_SIZE(2) + JSON_OBJECT_SIZE(4)> doc;
        doc["type"] = "fileResult";
        JsonObject data = doc.createNestedObject("data");
        data["op"] = op;
        data["path"] = path.c_str();
        data["ok"] = outcome.ok();
        data["error"] = outcome.ok() ? "" : outcome.message;
        answer(doc);
    }

    static void abortUpload(const char* why){
        if(!upload.isActive()){
            return;
        }
        SdFiles::abortPart(receivingPath, receiving);
        upload.end();
        SdCard::streamClosed();
        Serial.printf("FILES: upload of %s aborted (%s)\n", receivingPath.c_str(), why);
    }

    static void fileGet(const String& path){
        SdCard::Guard guard;
        if(sending || upload.isActive()){
            Serial.print("FILE:ERROR busy\n");
        }else if(!SdPath::isSafe(path.c_str())){
            Serial.print("FILE:ERROR invalid path\n");
        }else if(!(sending = SdCard::fs().open(path, FILE_READ)) || sending.isDirectory()){
            if(sending){
                sending.close();
            }
            Serial.print("FILE:ERROR not found\n");
        }else{
            SdCard::streamOpened();   // until FILE:END
            sentBytes = 0;
            crc = 0;
            Serial.printf("FILE:BEGIN %u\n", (unsigned)sending.size());
        }
    }

    static void fileList(const String& path){
        String entries;
        SdFiles::Outcome outcome = SdFiles::list(path, entries);
        StaticJsonDocument<JSON_OBJECT_SIZE(2) + JSON_OBJECT_SIZE(4)> doc;
        doc["type"] = "fileList";
        JsonObject data = doc.createNestedObject("data");
        data["path"] = path.c_str();
        data["ok"] = outcome.ok();
        if(outcome.ok()){
            data["entries"] = serialized(entries.c_str(), entries.length());   // not copied: alive until sent
        }else{
            data["error"] = outcome.message;
        }
        answer(doc);
    }

    static void filePut(const String& path, long size){
        if(sending || upload.isActive()){
            fileResult("put", path, {SdFiles::FAILED, "busy"});
            return;
        }
        if(size < 0){
            fileResult("put", path, {SdFiles::INVALID_PATH, "missing size"});
            return;
        }
        SdFiles::Outcome outcome = SdFiles::openPart(path, receiving);
        if(outcome.ok()){
            receivingPath = path;
            upload.begin((uint32_t)size, millis());
            SdCard::streamOpened();   // until filePutEnd or the abort
        }
        fileResult("put", path, outcome);
    }

    /**
     * A part of the upload. A damaged line (a byte lost on the way: bad base64, its CRC wrong) or one at another
     * offset than the robot has (a resent part) is not written - the ack says where the robot is and the host
     * sends from there; a line lost whole gets no answer and the host resends it.
     */
    static void fileData(uint32_t offset, const char* text, uint32_t partCrc){
        static uint8_t chunk[SerialUpload::MAX_CHUNK];
        if(!upload.isActive()){
            fileResult("put", "", {SdFiles::FAILED, "no upload"});
            return;
        }
        int n = SerialUpload::base64Decode(text, strlen(text), chunk, sizeof(chunk));
        bool intact = n >= 0 && SerialUpload::crc32Update(0, chunk, n) == partCrc;
        SerialUpload::State::Check check = intact ? upload.check(offset, n) : SerialUpload::State::WRONG_OFFSET;
        const char* error = nullptr;
        if(check == SerialUpload::State::PAST_THE_END){
            error = "more than the size";
        }else if(check == SerialUpload::State::ACCEPT && receiving.write(chunk, n) != (size_t)n){
            error = "write failed";
        }
        if(error != nullptr){
            String path = receivingPath;
            abortUpload(error);
            fileResult("put", path, {SdFiles::FAILED, error});
            return;
        }
        if(check == SerialUpload::State::ACCEPT){
            upload.add(chunk, n, millis());
        }
        Serial.printf("JSON:{\"type\":\"fileAck\",\"data\":{\"offset\":%u}}\n", (unsigned)upload.getReceived());
    }

    static void filePutEnd(uint32_t hostCrc){
        if(!upload.isActive()){
            fileResult("put", "", {SdFiles::FAILED, "no upload"});
            return;
        }
        String path = receivingPath;
        if(!upload.isComplete(hostCrc)){
            const char* error = upload.getReceived() != upload.getExpected() ? "incomplete" : "crc mismatch";
            abortUpload(error);
            fileResult("put", path, {SdFiles::FAILED, error});
            return;
        }
        SdFiles::Outcome outcome = SdFiles::finishPart(path, receiving, upload.getReceived(), upload.getExpected());
        upload.end();
        SdCard::streamClosed();
        fileResult("put", path, outcome);
    }

    /** The host gave up (an error on its side, Ctrl+C): stop the file going out / drop the one coming in */
    static void fileCancel(){
        if(sending){
            SdCard::Guard guard;
            sending.close();
            SdCard::streamClosed();
            Serial.print("FILE:ERROR cancelled\n");
        }
        abortUpload("cancelled");
    }

    /**
     * Diagnostics (read only): the PCA9685's MODE1 and every channel's LEDn_OFF_H - bit 4 = full off (no pulse), else
     * the pulse's high bits. {"type":"pcaRead","data":{"mode1":..,"offH":[16]}}. From the web task: one register
     * pointer write + read per register (the control loop's PCA writes are whole transactions, Wire locks each)
     */
    static void pcaRead(){
        auto readRegister = [](uint8_t reg) -> int {
            Wire.beginTransmission(Board::PCA_ADDRESS);
            Wire.write(reg);
            if(Wire.endTransmission(false) != 0 || Wire.requestFrom((int)Board::PCA_ADDRESS, 1) != 1){
                return -1;
            }
            return Wire.read();
        };
        String json = "{\"type\":\"pcaRead\",\"data\":{\"mode1\":" + String(readRegister(0x00)) + ",\"offH\":[";
        for(int channel = 0; channel < 16; channel++){
            json += (channel ? "," : "") + String(readRegister(0x09 + 4 * channel));   // LED0_OFF_H = 0x09
        }
        json += "]}}";
        Serial.printf("JSON:%s\n", json.c_str());
    }

    static bool isOwnType(const char* type){
        static const char* const OWN[] = {"blackboxList", "fileGet", "fileList", "fileRemove", "fileMkdir",
                                           "filePut", "fileData", "filePutEnd", "fileCancel", "pcaRead"};
        for(const char* own : OWN){
            if(strcmp(type, own) == 0){
                return true;
            }
        }
        return false;
    }

    /** Serial only messages (the line is parsed in place - only when it is ours); @return true if handled */
    static bool handleOwn(char* message){
        // the type alone, copied: the line stays intact for Websocket::handleMessage
        StaticJsonDocument<16> filter;
        filter["type"] = true;
        StaticJsonDocument<JSON_OBJECT_SIZE(1) + 32> head;
        if(deserializeJson(head, (const char*)message, DeserializationOption::Filter(filter))){
            return false;
        }
        String type = head["type"] | "";
        if(!isOwnType(type.c_str())){
            return false;
        }
        if(type == "fileCancel"){
            fileCancel();
            return true;
        }
        if(type == "pcaRead"){
            pcaRead();
            return true;
        }
        if(type == "blackboxList"){
            String json = "{\"type\":\"blackboxList\",\"data\":" + Blackbox::listJson() + "}";
            Serial.printf("JSON:%s\n", json.c_str());   // an answer asked for: may wait for room
            return true;
        }
        // zero-copy: the strings (a fileData's base64 too) stay in the line buffer
        StaticJsonDocument<JSON_OBJECT_SIZE(2) + JSON_OBJECT_SIZE(4)> doc;
        if(deserializeJson(doc, message)){
            if(type == "fileGet"){
                Serial.print("FILE:ERROR bad request\n");
            }else{
                fileResult(type.c_str(), "", {SdFiles::INVALID_PATH, "bad request"});
            }
            return true;
        }
        JsonObjectConst data = doc["data"];
        String path = data["path"] | "";
        if(type == "fileGet"){
            fileGet(path);
        }else if(type == "fileList"){
            fileList(path);
        }else if(type == "fileRemove"){
            fileResult("remove", path, SdFiles::remove(path));
        }else if(type == "fileMkdir"){
            fileResult("mkdir", path, SdFiles::makeDir(path));
        }else if(type == "filePut"){
            filePut(path, data["size"] | -1L);
        }else if(type == "fileData"){
            fileData(data["offset"] | 0xFFFFFFFFu, data["data"] | "", strtoul(data["crc"] | "", nullptr, 16));
        }else{
            filePutEnd(strtoul(data["crc"] | "", nullptr, 16));
        }
        return true;
    }

    void poll(){
        while(Serial.available() > 0){
            char c = (char)Serial.read();
            if(c == '\r'){
                continue;
            }
            if(c != '\n'){
                if(lineLength < LINE_SIZE - 1){
                    line[lineLength++] = c;
                }else{
                    lineTooLong = true;
                }
                continue;
            }
            line[lineLength] = 0;
            if(lineTooLong){
                Serial.print("SERIAL -> line too long, ignored\n");
            }else if(lineLength > 0 && line[0] == '{'){
                active = true;
                if(!handleOwn(line)){
                    Websocket::handleMessage(Websocket::SERIAL_CLIENT, "serial", line);
                }
            }
            lineLength = 0;
            lineTooLong = false;
        }
        sendFile();
        if(upload.isTimedOut(millis())){
            abortUpload("no data for 5 s");
        }
    }
}
