#include "screenShot.h"
#include <Arduino.h>
#include <string.h>
#include "websocket.h"
#include "remoteMessages.h"

namespace ScreenShot {

    static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
    static uint32_t client = 0;
    static volatile bool wanted = false;
    static volatile bool captured = false;
    static uint8_t copy[Remote::SCREEN_BYTES];
    static char text[Remote::SCREEN_TEXT];

    void request(uint32_t clientId){
        portENTER_CRITICAL(&lock);
        client = clientId;
        captured = false;
        wanted = true;
        portEXIT_CRITICAL(&lock);
    }

    void capture(const uint8_t* buffer){
        if(!wanted){
            return;
        }
        memcpy(copy, buffer, sizeof(copy));
        portENTER_CRITICAL(&lock);
        wanted = false;
        captured = true;
        portEXIT_CRITICAL(&lock);
    }

    void poll(){
        if(!captured){
            return;
        }
        portENTER_CRITICAL(&lock);
        uint32_t to = client;
        captured = false;
        portEXIT_CRITICAL(&lock);
        size_t n = Remote::screenShot(copy, text, sizeof(text));
        Websocket::sendTo(to, text, n);
    }
}
