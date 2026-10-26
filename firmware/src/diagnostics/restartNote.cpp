#include "restartNote.h"
#include <esp_attr.h>
#include <esp_system.h>

namespace RestartNote {

    /** A random-looking marker: the memory holds garbage after a power on */
    static const uint32_t MAGIC = 0x5EA1B007;
    RTC_NOINIT_ATTR static uint32_t magic;
    RTC_NOINIT_ATTR static uint32_t note;

    void leave(Health::RestartReason reason){
        note = reason;
        magic = MAGIC;
    }

    Health::RestartReason take(){
        bool noted = magic == MAGIC;
        magic = 0;
        switch(esp_reset_reason()){
            case ESP_RST_BROWNOUT: return Health::RESTART_BROWNOUT;
            case ESP_RST_PANIC: return Health::RESTART_PANIC;
            case ESP_RST_INT_WDT: case ESP_RST_TASK_WDT: case ESP_RST_WDT: return Health::RESTART_WATCHDOG;
            case ESP_RST_SW: return noted ? (Health::RestartReason)note : Health::RESTART_NONE;
            default: return Health::RESTART_NONE;
        }
    }
}
