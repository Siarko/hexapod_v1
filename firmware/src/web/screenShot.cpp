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
    /** The copied screen (1 KB): allocated by a request, freed once sent - not kept in RAM */
    static uint8_t* copy = nullptr;

    void request(uint32_t clientId){
        // the copy's buffer: kept while one is there (poll() frees it once sent - checked again under the lock)
        for(int attempt = 0; attempt < 2; attempt++){
            portENTER_CRITICAL(&lock);
            bool have = copy != nullptr;
            if(have){
                client = clientId;
                captured = false;
                wanted = true;
            }
            portEXIT_CRITICAL(&lock);
            if(have){
                return;
            }
            uint8_t* buffer = (uint8_t*)malloc(Remote::SCREEN_BYTES);
            if(buffer == nullptr){
                return;   // no memory: no answer (the client times out)
            }
            portENTER_CRITICAL(&lock);
            if(copy == nullptr){
                copy = buffer;
                buffer = nullptr;
            }
            portEXIT_CRITICAL(&lock);
            free(buffer);
        }
    }

    void capture(const uint8_t* buffer){
        if(!wanted || copy == nullptr){
            return;
        }
        memcpy(copy, buffer, Remote::SCREEN_BYTES);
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
        char* text = (char*)malloc(Remote::SCREEN_TEXT);   // only while sending
        if(text != nullptr){
            size_t n = Remote::uiState(*d, uiMode, text, Remote::SCREEN_TEXT);
            Websocket::sendTo(to, text, n);
            free(text);
        }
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
        char* text = (char*)malloc(Remote::SCREEN_TEXT);   // only while sending
        if(text != nullptr){
            size_t n = Remote::screenShot(copy, text, Remote::SCREEN_TEXT);
            Websocket::sendTo(to, text, n);
            free(text);
        }
        portENTER_CRITICAL(&lock);
        uint8_t* done = wanted ? nullptr : copy;   // kept while a newer request waits
        if(done != nullptr){
            copy = nullptr;
        }
        portEXIT_CRITICAL(&lock);
        free(done);
    }
}
