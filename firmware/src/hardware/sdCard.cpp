#include "sdCard.h"
#include <Arduino.h>
#include <SD.h>
#include <SPI.h>
#include <ESPAsyncWebServer.h>
#include <atomic>
#include <memory>

#ifdef CPU_PROFILE
/** fileResponse's reads, reported by diagnostics/cpuProfile */
std::atomic<uint32_t> diagReadUs(0), diagReadBytes(0), diagReads(0), diagReadMaxUs(0);
#endif

namespace SdCard {

    /** A stream closed this recently still has its file open (the library closes it after the callback) */
    static const uint32_t STREAM_SETTLE_MS = 1000;

    static std::atomic<int> streams(0);
    static std::atomic<uint32_t> lastClosedMs(0);

    static SemaphoreHandle_t mutex(){
        static SemaphoreHandle_t m = xSemaphoreCreateRecursiveMutex();
        return m;
    }

    void lock(){
        xSemaphoreTakeRecursive(mutex(), portMAX_DELAY);
    }

    void unlock(){
        xSemaphoreGiveRecursive(mutex());
    }

    void streamOpened(){
        streams++;
    }

    void streamClosed(){
        lastClosedMs = millis();
        streams--;
    }

    void trackRequest(AsyncWebServerRequest* request){
        streamOpened();
        request->onDisconnect([](){ streamClosed(); });
    }

    static const char* contentTypeOf(const String& path){
        static const char* const TYPES[][2] = {
            {".html", "text/html"}, {".htm", "text/html"}, {".css", "text/css"}, {".js", "text/javascript"},
            {".json", "application/json"}, {".png", "image/png"}, {".ico", "image/x-icon"},
            {".svg", "image/svg+xml"}, {".txt", "text/plain"},
        };
        for(const auto& type : TYPES){
            if(path.endsWith(type[0])){
                return type[1];
            }
        }
        return "application/octet-stream";
    }

    AsyncWebServerResponse* fileResponse(AsyncWebServerRequest* request, const String& path, const char* contentType){
        if(!SD.exists(path)){
            return nullptr;   // open() would print the driver's error
        }
        File file = SD.open(path, FILE_READ);
        if(!file || file.isDirectory()){
            return nullptr;
        }
        size_t size = file.size();
        auto open = std::make_shared<File>(file);   // closed with the response (its filler)
        trackRequest(request);
        return request->beginResponse(contentType ? contentType : contentTypeOf(path), size,
                                      [open](uint8_t* buffer, size_t maxLen, size_t index) -> size_t {
#ifdef CPU_PROFILE
            uint32_t began = micros();
#endif
            int n = open->read(buffer, maxLen);
#ifdef CPU_PROFILE
            uint32_t us = micros() - began;
            diagReadUs += us; diagReads++; diagReadBytes += n > 0 ? n : 0;
            if(us > diagReadMaxUs) diagReadMaxUs = us;
#endif
            vTaskDelay(2);   // let IDLE0 and the Wi-Fi stack breathe (see the header)
            return n > 0 ? n : 0;
        });
    }

    Remount remount(uint32_t spiHz){
        Guard guard;
        if(streams > 0 || millis() - lastClosedMs < STREAM_SETTLE_MS){
            return BUSY;
        }
        SD.end();
        return SD.begin(SS, SPI, spiHz) ? REMOUNTED : FAILED;
    }
}
