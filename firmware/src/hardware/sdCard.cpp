#include "sdCard.h"
#include <Arduino.h>
#include <SD.h>
#include <SPI.h>
#include <ESPAsyncWebServer.h>
#include <atomic>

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

    Remount remount(uint32_t spiHz){
        Guard guard;
        if(streams > 0 || millis() - lastClosedMs < STREAM_SETTLE_MS){
            return BUSY;
        }
        SD.end();
        return SD.begin(SS, SPI, spiHz) ? REMOUNTED : FAILED;
    }
}
