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

    static uint32_t uiClient = 0;
    static volatile bool uiAsked = false;
    static Ui::Description* uiReady = nullptr;
    static const char* uiMode = "";

    void requestUi(uint32_t clientId){
        portENTER_CRITICAL(&lock);
        uiClient = clientId;
        uiAsked = true;
        portEXIT_CRITICAL(&lock);
    }

    bool uiWanted(){
        return uiAsked;
    }

    void captureUi(Ui::Description* description, const char* mode){
        portENTER_CRITICAL(&lock);
        bool take = uiAsked && uiReady == nullptr;
        if(take){
            uiReady = description;
            uiMode = mode;
            uiAsked = false;
        }
        portEXIT_CRITICAL(&lock);
        if(!take){
            delete description;
        }
    }

    static void pollUi(){
        portENTER_CRITICAL(&lock);
        Ui::Description* d = uiReady;
        uint32_t to = uiClient;
        portEXIT_CRITICAL(&lock);
        if(d == nullptr){
            return;
        }
        // the screenshot's text buffer is free here (this task sends both)
        size_t n = Remote::uiState(*d, uiMode, text, sizeof(text));
        Websocket::sendTo(to, text, n);
        portENTER_CRITICAL(&lock);
        uiReady = nullptr;
        portEXIT_CRITICAL(&lock);
        delete d;
    }

    void poll(){
        pollUi();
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
