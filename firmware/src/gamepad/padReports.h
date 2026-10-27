#ifndef GAMEPAD_PAD_REPORTS_H2S_H
#define GAMEPAD_PAD_REPORTS_H2S_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

/*
 * A Bluetooth gamepad's input reports -> one common state (docs/firmware.md Gamepad). Both pads the user has talk BLE
 * HID-over-GATT; the report's bytes come without the report id (the GATT characteristic is the report). No Arduino
 * dependencies, host tested (test_pad).
 *
 * - Xbox Wireless Controller (firmware 5.x, BLE): report 1, 16 bytes - sticks u16 0..65535 (y: 0 = up), triggers
 *   u16 0..1023, the d-pad as a hat (0 = none, 1 = up, clockwise to 8), buttons in bytes 13-15.
 * - Steam Controller (2026, "Triton", BLE): Valve's own report 0x45 (SDL's TritonMTUNoQuat_t, packed): seq u8, buttons
 *   u32, triggers i16 0..32767, sticks i16 (y: + = up), then the pads and the IMU (not used). Lizard mode (the pad as a
 *   mouse / keyboard) is turned off with a feature report every few seconds, as SDL does (steamLizardOff).
 */
namespace Pad {

    enum Kind : uint8_t { KIND_UNKNOWN, KIND_XBOX, KIND_STEAM };

    /** The buttons the robot uses, one bit each (State::buttons) */
    enum Button : uint32_t {
        BTN_A = 1u << 0, BTN_B = 1u << 1, BTN_X = 1u << 2, BTN_Y = 1u << 3,
        BTN_LB = 1u << 4, BTN_RB = 1u << 5,
        /** Xbox: View (two squares); Steam: View */
        BTN_VIEW = 1u << 6,
        /** Xbox: Menu (three lines); Steam: Menu */
        BTN_MENU = 1u << 7,
        BTN_L3 = 1u << 8, BTN_R3 = 1u << 9,
        BTN_UP = 1u << 10, BTN_DOWN = 1u << 11, BTN_LEFT = 1u << 12, BTN_RIGHT = 1u << 13,
        /** Xbox: the Xbox button; Steam: the Steam button */
        BTN_HOME = 1u << 14,
    };

    const int BUTTON_COUNT = 15;

    /** A button's short name (Button bit i, 0..BUTTON_COUNT-1; the pad input screen's events) */
    inline const char* buttonName(int i){
        static const char* const NAMES[BUTTON_COUNT] = {"A", "B", "X", "Y", "LB", "RB", "View", "Menu", "L3", "R3",
                                                        "Up", "Down", "Left", "Right", "Home"};
        return i >= 0 && i < BUTTON_COUNT ? NAMES[i] : "?";
    }

    /** USB vendor ids (the Device Information service's PnP ID) */
    const uint16_t VENDOR_MICROSOFT = 0x045E, VENDOR_VALVE = 0x28DE;

    const uint8_t XBOX_REPORT_ID = 1;
    const uint8_t STEAM_REPORT_ID = 0x45;
    /** The Steam Controller's feature report with its settings (SDL: report 1, ID_SET_SETTINGS_VALUES) */
    const uint8_t STEAM_FEATURE_REPORT_ID = 1;
    const int STEAM_FEATURE_BYTES = 64;
    /** Lizard mode comes back by itself (the pad's watchdog): turned off again this often (SDL: 3 s) */
    const uint32_t STEAM_LIZARD_OFF_MS = 3000;

    /** Stick deflection under this (percent) = 0: a released stick doesn't return exactly to the centre */
    const int DEADZONE = 10;

    struct State{
        /** -100..100; x: + = right, y: + = up (forward) */
        int8_t lx = 0, ly = 0, rx = 0, ry = 0;
        /** 0..100 */
        uint8_t lt = 0, rt = 0;
        /** Button bits */
        uint32_t buttons = 0;
    };

    inline Kind kindOfVendor(uint16_t vendor){
        return vendor == VENDOR_MICROSOFT ? KIND_XBOX : vendor == VENDOR_VALVE ? KIND_STEAM : KIND_UNKNOWN;
    }

    /** By the advertised name when the PnP ID is not there */
    inline Kind kindOfName(const char* name){
        if(strstr(name, "Xbox") != nullptr){
            return KIND_XBOX;
        }
        if(strstr(name, "Steam") != nullptr){
            return KIND_STEAM;
        }
        return KIND_UNKNOWN;
    }

    inline const char* kindName(Kind kind){
        return kind == KIND_XBOX ? "Xbox" : kind == KIND_STEAM ? "Steam" : "?";
    }

    /** The input report the robot reads */
    inline uint8_t reportIdOf(Kind kind){
        return kind == KIND_STEAM ? STEAM_REPORT_ID : XBOX_REPORT_ID;
    }

    /**
     * An axis value within [min, max] -> -100..100, the centre 0, the dead zone cut out (the rest rescaled: just out of
     * the dead zone = 1)
     */
    inline int8_t axis(int32_t value, int32_t min, int32_t max){
        int32_t centre2 = min + max;   // twice the centre: no rounding for odd ranges
        int32_t span2 = max - min;
        int32_t percent = (int32_t)((int64_t)(2 * value - centre2) * 100 / span2);
        percent = percent < -100 ? -100 : percent > 100 ? 100 : percent;
        int32_t magnitude = percent < 0 ? -percent : percent;
        if(magnitude < DEADZONE){
            return 0;
        }
        int32_t scaled = 1 + (magnitude - DEADZONE) * 99 / (100 - DEADZONE);
        return (int8_t)(percent < 0 ? -scaled : scaled);
    }

    /** A trigger 0..max -> 0..100 */
    inline uint8_t trigger(int32_t value, int32_t max){
        value = value < 0 ? 0 : value > max ? max : value;
        return (uint8_t)(value * 100 / max);
    }

    inline uint16_t u16(const uint8_t* p){ return (uint16_t)(p[0] | (p[1] << 8)); }
    inline int16_t i16(const uint8_t* p){ return (int16_t)u16(p); }
    inline uint32_t u32(const uint8_t* p){ return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }

    /** The d-pad's hat (1 = up, clockwise to 8; 0 or anything else = none) -> direction bits */
    inline uint32_t hatButtons(uint8_t hat){
        static const uint32_t DIRECTIONS[9] = {0, BTN_UP, BTN_UP | BTN_RIGHT, BTN_RIGHT, BTN_RIGHT | BTN_DOWN, BTN_DOWN,
                                               BTN_DOWN | BTN_LEFT, BTN_LEFT, BTN_LEFT | BTN_UP};
        return hat <= 8 ? DIRECTIONS[hat] : 0;
    }

    /** Xbox report 1 (without the id). @return false: too short */
    inline bool parseXbox(const uint8_t* d, size_t n, State& out){
        if(n < 15){
            return false;
        }
        out.lx = axis(u16(d + 0), 0, 65535);
        out.ly = (int8_t)-axis(u16(d + 2), 0, 65535);
        out.rx = axis(u16(d + 4), 0, 65535);
        out.ry = (int8_t)-axis(u16(d + 6), 0, 65535);
        out.lt = trigger(u16(d + 8), 1023);
        out.rt = trigger(u16(d + 10), 1023);
        uint32_t b = hatButtons(d[12]);
        uint8_t main = d[13], centre = d[14];
        if(main & 0x01) b |= BTN_A;
        if(main & 0x02) b |= BTN_B;
        if(main & 0x08) b |= BTN_X;
        if(main & 0x10) b |= BTN_Y;
        if(main & 0x40) b |= BTN_LB;
        if(main & 0x80) b |= BTN_RB;
        if(centre & 0x04) b |= BTN_VIEW;
        if(centre & 0x08) b |= BTN_MENU;
        if(centre & 0x10) b |= BTN_HOME;
        if(centre & 0x20) b |= BTN_L3;
        if(centre & 0x40) b |= BTN_R3;
        out.buttons = b;
        return true;
    }

    /** Steam Controller (2026) report 0x45 (without the id). @return false: too short */
    inline bool parseSteam(const uint8_t* d, size_t n, State& out){
        if(n < 17){
            return false;
        }
        uint32_t raw = u32(d + 1);
        out.lt = trigger(i16(d + 5), 32767);
        out.rt = trigger(i16(d + 7), 32767);
        out.lx = axis(i16(d + 9), -32768, 32767);
        out.ly = axis(i16(d + 11), -32768, 32767);
        out.rx = axis(i16(d + 13), -32768, 32767);
        out.ry = axis(i16(d + 15), -32768, 32767);
        // SDL's TritonButtons bits -> ours
        static const struct { uint8_t bit; uint32_t button; } MAP[] = {
            {0, BTN_A}, {1, BTN_B}, {2, BTN_X}, {3, BTN_Y}, {5, BTN_R3}, {6, BTN_VIEW}, {9, BTN_RB}, {10, BTN_DOWN},
            {11, BTN_RIGHT}, {12, BTN_LEFT}, {13, BTN_UP}, {14, BTN_MENU}, {15, BTN_L3}, {16, BTN_HOME}, {19, BTN_LB},
        };
        uint32_t b = 0;
        for(const auto& m : MAP){
            if(raw & (1u << m.bit)){
                b |= m.button;
            }
        }
        out.buttons = b;
        return true;
    }

    inline bool parse(Kind kind, const uint8_t* d, size_t n, State& out){
        return kind == KIND_STEAM ? parseSteam(d, n, out) : parseXbox(d, n, out);
    }

    /**
     * The Steam Controller's "lizard mode off" - the feature report's bytes without the id (64): message
     * ID_SET_SETTINGS_VALUES (0x87), length 3, setting SETTING_LIZARD_MODE (9) = LIZARD_MODE_OFF (0)
     */
    inline void steamLizardOff(uint8_t out[STEAM_FEATURE_BYTES]){
        memset(out, 0, STEAM_FEATURE_BYTES);
        out[0] = 0x87;
        out[1] = 3;
        out[2] = 9;
    }
}

#endif
