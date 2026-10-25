#include "imuTask.h"

namespace ImuTask {

    /**
     * Above AsyncTCP (10) and the web task (6) on core 0 - serving files / WebSocket bursts must not delay the read
     * past the tick; below lwIP / Wi-Fi (18+). A read is short and mostly waits for the bus
     */
    static const UBaseType_t PRIORITY = 11;
    static const uint32_t STACK = 3072;

    static Imu* imu = nullptr;
    static TaskHandle_t handle = nullptr;
    static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
    static Imu::Sample latest;
    static uint32_t latestUs = 0;
    static bool fresh = false;

    static void task(void*){
        Imu::Sample sample;
        for(;;){
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            uint32_t start = micros();
            bool read = imu->read(sample);
            uint32_t us = micros() - start;
            if(read){
                portENTER_CRITICAL(&lock);
                latest = sample;
                latestUs = us;
                fresh = true;
                portEXIT_CRITICAL(&lock);
            }
        }
    }

    bool begin(Imu& device){
        imu = &device;
        if(xTaskCreatePinnedToCore(task, "Imu", STACK, nullptr, PRIORITY, &handle, 0) != pdPASS){
            handle = nullptr;
            return false;
        }
        return true;
    }

    bool isRunning(){
        return handle != nullptr;
    }

    void request(){
        if(handle != nullptr){
            xTaskNotifyGive(handle);
        }
    }

    bool take(Imu::Sample& out, uint32_t& readUs){
        bool got = false;
        portENTER_CRITICAL(&lock);
        if(fresh){
            out = latest;
            readUs = latestUs;
            fresh = false;
            got = true;
        }
        portEXIT_CRITICAL(&lock);
        return got;
    }
}
