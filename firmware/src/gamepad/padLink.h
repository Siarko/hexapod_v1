#ifndef GAMEPAD_PAD_LINK_H2S_H
#define GAMEPAD_PAD_LINK_H2S_H

#include <stdint.h>
#include "padReports.h"

/*
 * The Bluetooth gamepad's link (bluetoothPad.cpp, NimBLE; docs/firmware.md Gamepad): its state for the OLED and the
 * remotes, the pairing scan's results. These types have no Arduino dependencies (the settings screens use them in the
 * host tests).
 */
namespace PadLink {

    enum State : uint8_t {
        /** Not in bluetooth mode */
        OFF,
        /** No pad paired */
        NO_PAD,
        /** Waiting for the paired pad (switch it on) */
        SEARCHING,
        /** Connecting, pairing, finding its reports */
        CONNECTING,
        CONNECTED,
    };

    inline const char* stateName(State s){
        switch(s){
            case NO_PAD: return "no pad";
            case SEARCHING: return "searching";
            case CONNECTING: return "connecting";
            case CONNECTED: return "connected";
            default: return "off";
        }
    }

    const int PAD_NAME_MAX = 31;

    struct Status{
        State state = OFF;
        /** The paired pad (empty: none) */
        char name[PAD_NAME_MAX + 1] = "";
        char address[18] = "";
        Pad::Kind kind = Pad::KIND_UNKNOWN;
        /** %, -1 = not known */
        int8_t battery = -1;
        int8_t rssi = 0;
        /** Input reports since the connection */
        uint32_t reports = 0;
        /** Seconds in this state */
        uint32_t seconds = 0;
        /** The last pairing's / connection's failure ("" = none) */
        char error[32] = "";
    };

    enum ScanState : uint8_t { SCAN_IDLE, SCAN_RUNNING, SCAN_DONE, SCAN_FAILED };

    struct Found{
        char name[PAD_NAME_MAX + 1];
        char address[18];
        uint8_t addressType;
        int8_t rssi;
    };

    const int FOUND_MAX = 8;

    struct ScanResults{
        ScanState state = SCAN_IDLE;
        int count = 0;
        /** In the order found (a live list: nothing moves under the cursor) */
        Found found[FOUND_MAX];
    };

    enum PairState : uint8_t { PAIR_IDLE, PAIR_RUNNING, PAIR_DONE, PAIR_FAILED };
}

#endif
