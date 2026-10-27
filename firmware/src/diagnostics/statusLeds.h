#ifndef DIAGNOSTICS_STATUS_LEDS_H2S_H
#define DIAGNOSTICS_STATUS_LEDS_H2S_H

#include <stdint.h>
#include "../web/link.h"

/*
 * The board's 4 LEDs (docs/firmware.md Status LEDs; user 2026-10-27). During setup() each lights when its stage is done
 * - a hang leaves the last one as the clue: red = setup() started, green 1 = the I2C bus (OLED, PCA9685, IMU), green 2 =
 * storage (settings / calibration in NVS, the SD card), yellow = the rest (network task, servos, menu). From loop() the
 * boot result stays BOOT_SHOW_MS (a stage done with a fault - a device missing, no SD card - blinks 4x a second), all off
 * for GAP_MS, then the live status:
 *   yellow  - the pulse: a 100 ms flash a second, or (servos driven) on with a 100 ms dip a second; still = loop stuck
 *   green 1 - Wi-Fi: on = hotspot / connected, 2 Hz = joining, a double flash a second = the fallback hotspot
 *   green 2 - the controller: on = holds the token, commands fresh; 1 Hz = holds it, nothing fresh; off = nobody
 *   red     - problems (the OLED's): on = any, 4 Hz = a critical one
 * Patterns are functions of the time alone. No Arduino dependencies, host tested (test_status_leds).
 */
namespace StatusLeds {

    enum Led { RED = 0, GREEN_1, GREEN_2, YELLOW, COUNT };
    enum Stage : uint8_t { PENDING = 0, OK, FAILED };

    const uint32_t BOOT_SHOW_MS = 2000;
    const uint32_t GAP_MS = 300;
    /** The fast blink: 4 Hz (user) */
    const uint32_t FAST_PERIOD_MS = 250;

    struct Inputs{
        /** Walk, manual, the calibration, the servo test */
        bool servosDriven = false;
        Link::State link = Link::OFF;
        /** A remote holds the control token */
        bool controllerHolds = false;
        /** Its commands (manual: poses) are fresh */
        bool controllerFresh = false;
        bool anyProblem = false;
        bool criticalProblem = false;
    };

    inline bool fast(uint32_t t){ return t % FAST_PERIOD_MS < FAST_PERIOD_MS / 2; }

    class Logic{
    public:
        /** setup() ended with these stages (index = Led) */
        void bootDone(const Stage done[COUNT], uint32_t nowMs){
            for(int i = 0; i < COUNT; i++){
                stages[i] = done[i];
            }
            bootEndMs = nowMs;
        }

        /** The LEDs now (index = Led) */
        void update(const Inputs& in, uint32_t nowMs, bool out[COUNT]) const {
            uint32_t sinceBoot = nowMs - bootEndMs;
            if(sinceBoot < BOOT_SHOW_MS){
                for(int i = 0; i < COUNT; i++){
                    out[i] = stages[i] == OK || (stages[i] == FAILED && fast(sinceBoot));
                }
                return;
            }
            if(sinceBoot < BOOT_SHOW_MS + GAP_MS){
                for(int i = 0; i < COUNT; i++){
                    out[i] = false;
                }
                return;
            }
            uint32_t second = nowMs % 1000;
            out[YELLOW] = in.servosDriven ? second >= 100 : second < 100;
            switch(in.link){
                case Link::HOTSPOT:
                case Link::CONNECTED: out[GREEN_1] = true; break;
                case Link::CONNECTING: out[GREEN_1] = nowMs % 500 < 250; break;
                case Link::FALLBACK: out[GREEN_1] = second < 100 || (second >= 200 && second < 300); break;
                default: out[GREEN_1] = false; break;
            }
            out[GREEN_2] = in.controllerHolds && (in.controllerFresh || second < 500);
            out[RED] = in.criticalProblem ? fast(nowMs) : in.anyProblem;
        }

    private:
        Stage stages[COUNT] = {};
        uint32_t bootEndMs = 0;
    };
}

#endif
