#include "serialLink.h"
#include <SD.h>
#include "websocket.h"
#include "sdPath.h"
#include "../blackbox/blackbox.h"
#include "../hardware/sdCard.h"
#include <ArduinoJson.h>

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

    static uint32_t crc32Update(uint32_t c, const uint8_t* data, size_t length){
        c = ~c;
        for(size_t i = 0; i < length; i++){
            c ^= data[i];
            for(int k = 0; k < 8; k++){
                c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1)));
            }
        }
        return ~c;
    }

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

    /** The next parts of the file going out, as many as the TX buffer takes now */
    static void sendFile(){
        static uint8_t chunk[FILE_CHUNK];
        // "FILE:" + base64 + "\n" in one buffer, one write (web task only)
        static char text[5 + FILE_CHUNK / 3 * 4 + 8] = "FILE:";
        while(sending && (size_t)Serial.availableForWrite() > sizeof(text)){
            int n = sending.read(chunk, FILE_CHUNK);
            if(n <= 0){
                char end[48];
                snprintf(end, sizeof(end), "FILE:END %u %08x\n", (unsigned)sentBytes, (unsigned)crc);
                Serial.print(end);
                sending.close();
                SdCard::streamClosed();
                return;
            }
            crc = crc32Update(crc, chunk, n);
            sentBytes += n;
            size_t length = 5 + base64(chunk, n, text + 5);
            text[length++] = '\n';
            Serial.write((const uint8_t*)text, length);
        }
    }

    /** Serial only messages; @return true if handled */
    static bool handleOwn(const char* message){
        if(strstr(message, "\"blackboxList\"") != nullptr){
            String json = "{\"type\":\"blackboxList\",\"data\":" + Blackbox::listJson() + "}";
            Serial.printf("JSON:%s\n", json.c_str());   // an answer asked for: may wait for room
            return true;
        }
        if(strstr(message, "\"fileGet\"") == nullptr){
            return false;
        }
        // the message is read-only: ArduinoJson copies its strings into the document (the path: up to ~100 chars)
        StaticJsonDocument<JSON_OBJECT_SIZE(4) + 256> doc;
        if(deserializeJson(doc, message)){
            Serial.print("FILE:ERROR bad request\n");
            return true;
        }
        const char* path = doc["data"]["path"] | "";
        SdCard::Guard guard;
        if(sending){
            Serial.print("FILE:ERROR busy\n");
        }else if(!SdPath::isSafe(path)){
            Serial.print("FILE:ERROR invalid path\n");
        }else if(!(sending = SD.open(path, FILE_READ)) || sending.isDirectory()){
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
    }
}
