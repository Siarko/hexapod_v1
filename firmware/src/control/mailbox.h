#ifndef MAILBOX_H2S_H
#define MAILBOX_H2S_H

#include <Arduino.h>

/*
 * Hands the latest value of T from one task to another: a FreeRTOS queue of length 1, the writer
 * overwrites, the reader peeks. Only the newest value matters - nothing queues up behind a slow reader,
 * and no task ever sees a half-written value. T must be trivially copyable.
 */
template<typename T>
class Mailbox{
public:
    /** Call once before any post()/read() */
    void begin(){
        queue = xQueueCreate(1, sizeof(T));
    }

    /** Any task, never blocks */
    void post(const T& value){
        xQueueOverwrite(queue, &value);
    }

    /** @return false if nothing was posted yet */
    bool read(T& value){
        return xQueuePeek(queue, &value, 0) == pdTRUE;
    }

private:
    QueueHandle_t queue = nullptr;
};

#endif
