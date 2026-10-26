#ifndef DIAGNOSTICS_PROBLEM_SCREEN_H2S_H
#define DIAGNOSTICS_PROBLEM_SCREEN_H2S_H

#include <U8g2lib.h>
#include "health.h"

/**
 * The OLED's problems popup (2026-10-26, user: "Na oledzie powinien pojawiać się popup z listą problemów"): opens when a
 * problem appears (Health::Monitor::takeAppeared), covers the screen with the list, closes on a short PRESS (BoardUi
 * consumes that press) or after SHOW_MS, opens again on the next new problem. While any problem is active every screen
 * gets a "!n" marker in its bottom right corner; the joystick RIGHT - towards the marker - opens the list again (user:
 * "kliknięcie joystickiem w prawo - tam gdzie ikonka"; not in calibration / servo test, where RIGHT picks a joint / leg).
 */
class ProblemScreen{
public:
    /** The popup closes by itself after this, ms */
    static const uint32_t SHOW_MS = 8000;

    /** Every tick, after the health monitor's update */
    void update(Health::Monitor& health, uint32_t nowMs){
        problemCount = health.count();
        if(health.takeAppeared()){
            open = true;
            openedMs = nowMs;
        }
        if(open && (nowMs - openedMs >= SHOW_MS || health.count() == 0)){
            open = false;
        }
    }

    bool isOpen() const { return open; }
    /** The list again (the RIGHT button). @return false: no problem to show */
    bool reopen(uint32_t nowMs){
        if(problemCount == 0){
            return false;
        }
        open = true;
        openedMs = nowMs;
        return true;
    }
    void close(){ open = false; }

    /** The popup instead of the screen (into the buffer, not sent) */
    void draw(U8G2& display, const Health::Monitor& health) const;
    /**
     * "!n" in the bottom right corner over whatever was drawn, if any problem is active - blinking (user: "Dodaj miganie
     * znacznika żeby zwracał uwagę"): filled / outlined every BLINK_MS, readable in both
     */
    static void drawMarker(U8G2& display, const Health::Monitor& health, uint32_t nowMs);
    static const uint32_t BLINK_MS = 500;

private:
    bool open = false;
    uint32_t openedMs = 0;
    int problemCount = 0;
};

#endif
