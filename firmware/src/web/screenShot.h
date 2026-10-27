#ifndef WEB_SCREEN_SHOT_H2S_H
#define WEB_SCREEN_SHOT_H2S_H

#include <stdint.h>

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
    /** The web task: a captured screen to its client */
    void poll();
}

#endif
