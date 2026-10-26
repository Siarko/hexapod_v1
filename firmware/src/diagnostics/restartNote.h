#ifndef DIAGNOSTICS_RESTART_NOTE_H2S_H
#define DIAGNOSTICS_RESTART_NOTE_H2S_H

#include "health.h"

/**
 * Why the board restarted itself, kept over the restart in RTC memory (not cleared by a software reset) - the self-repair
 * (Health::REPAIR_BOARD) leaves a note, the next boot's health popup says "RESTARTED: NO MEMORY". A power on wipes it.
 */
namespace RestartNote {
    /** Before esp_restart() */
    void leave(Health::RestartReason reason);
    /** At boot, once: this boot's reason (esp_reset_reason, or the note after a software reset); clears the note */
    Health::RestartReason take();
}

#endif
