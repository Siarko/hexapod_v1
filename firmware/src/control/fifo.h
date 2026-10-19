#ifndef FIFO_H2S_H
#define FIFO_H2S_H

#include <Arduino.h>

/*
 * Values of T from one task to another in order: a FreeRTOS queue, neither side ever waits - a full queue
 * refuses the value (the writer counts it), an empty one returns nothing. T must be trivially copyable.
 */
template<typename T>
class Fifo{
public:
    /** Call once before any push()/pop() */
    void begin(int length){
        queue = xQueueCreate(length, sizeof(T));
    }

    /** @return false if the queue is full - the value is dropped */
    bool push(const T& value){
        return xQueueSend(queue, &value, 0) == pdTRUE;
    }

    /** @return false if nothing is queued */
    bool pop(T& value){
        return xQueueReceive(queue, &value, 0) == pdTRUE;
    }

private:
    QueueHandle_t queue = nullptr;
};

#endif
