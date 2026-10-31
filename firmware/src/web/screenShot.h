#ifndef WEB_SCREEN_SHOT_H2S_H
#define WEB_SCREEN_SHOT_H2S_H

#include <stdint.h>
#include "../ui/description.h"

/*
 * {"type":"screen"} from any client -> what the OLED shows, as a screen message (Remote::screenShot) to that client:
 * the control loop copies its buffer after the next frame is drawn, the web task sends it. With the button command
 * (robot.py press / screen) the OLED's screens are driven and checked from a computer.
 */
namespace ScreenShot {
    /** A client asked (the web task / AsyncTCP) - a newer request replaces an older one */
    void request(uint32_t clientId);
    /** The control loop, after a frame was drawn into buffer: copied if a request waits */
    void capture(const uint8_t* buffer);
    /** The web task: a captured screen / ui description to its client */
    void poll();

    /** {"type":"ui"}: the screen as text (Remote::uiState) - a newer request replaces an older one */
    void requestUi(uint32_t clientId);
    /** The control loop: a ui request waits (then describe the screen and hand it over) */
    bool uiWanted();
    /** The control loop: the description (allocated for it - freed here once sent, or now if nobody waits) */
    void captureUi(Ui::Description* description, const char* mode);
}

#endif
