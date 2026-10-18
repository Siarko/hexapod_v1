#ifndef COMMAND_MAILBOX_H2S_H
#define COMMAND_MAILBOX_H2S_H

#include <Arduino.h>
#include "command.h"

/*
 * Hands the latest command from the network task(s) to the control loop: a FreeRTOS queue of length 1,
 * the writer overwrites, the reader peeks. Only the newest command matters - nothing queues up behind a
 * slow tick, and no task ever sees a half-written command.
 */
class CommandMailbox{
public:
    /** Call once before any post()/read() */
    void begin(){
        queue = xQueueCreate(1, sizeof(Control::Command));
    }

    /** Any task, never blocks */
    void post(const Control::Command& command){
        xQueueOverwrite(queue, &command);
    }

    /** @return false if nothing was posted yet */
    bool read(Control::Command& command){
        return xQueuePeek(queue, &command, 0) == pdTRUE;
    }

private:
    QueueHandle_t queue = nullptr;
};

#endif
