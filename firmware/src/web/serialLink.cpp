#include "serialLink.h"
#include <SD.h>
#include "websocket.h"
#include "sdPath.h"
#include "../blackbox/blackbox.h"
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

    bool sendJson(const char* json, size_t length){
        if(!active || sending || !room(length + 6)){
            return false;
        }
        Serial.write("JSON:", 5);
        Serial.write((const uint8_t*)json, length);
        Serial.write('\n');
        return true;
    }

    /** The next parts of the file going out, as many as the TX buffer takes now */
    static void sendFile(){
        static uint8_t chunk[FILE_CHUNK];
        static char text[FILE_CHUNK / 3 * 4 + 8];
        while(sending && (size_t)Serial.availableForWrite() > sizeof(text) + 8){
            int n = sending.read(chunk, FILE_CHUNK);
            if(n <= 0){
                char end[48];
                snprintf(end, sizeof(end), "FILE:END %u %08x\n", (unsigned)sentBytes, (unsigned)crc);
                Serial.print(end);
                sending.close();
                return;
            }
            crc = crc32Update(crc, chunk, n);
            sentBytes += n;
            size_t length = base64(chunk, n, text);
            Serial.write("FILE:", 5);
            Serial.write((const uint8_t*)text, length);
            Serial.write('\n');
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
            Serial.println("FILE:ERROR bad request");
            return true;
        }
        const char* path = doc["data"]["path"] | "";
        if(sending){
            Serial.println("FILE:ERROR busy");
        }else if(!SdPath::isSafe(path)){
            Serial.println("FILE:ERROR invalid path");
        }else if(!(sending = SD.open(path, FILE_READ)) || sending.isDirectory()){
            if(sending){
                sending.close();
            }
            Serial.println("FILE:ERROR not found");
        }else{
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
                Serial.println("SERIAL -> line too long, ignored");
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
