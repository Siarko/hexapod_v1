#ifndef DIAGNOSTICS_HEALTH_H2S_H
#define DIAGNOSTICS_HEALTH_H2S_H

#include <stdint.h>
#include <stdio.h>

/*
 * What is wrong with the robot now - for the OLED's problems popup, robotState `problems` and the black box (2026-10-26,
 * user: "potrzebujemy na samym robocie jakiejś informacji w przypadku kiedy występują problemy"; B32: the Wi-Fi died of
 * memory and nothing on the robot said so). Fed once a second; a problem shows after its condition held for its onset
 * time and clears after the condition is gone for CLEAR_S. Also decides the Wi-Fi self-repair (menu only).
 * No Arduino dependencies, unit tested on the host.
 */
namespace Health {

    enum Problem : uint8_t {
        LOW_MEMORY, WIFI_STARVED, WIFI_DOWN, SD_MISSING, SD_ERRORS, BLACKBOX_DROPPING, IMU, BATTERY_LOW, OVERRUNS,
        CONTROLLER_LOST, SERVOS_OFF, RESTARTED, PROBLEM_COUNT
    };

    /** robotState `problems` / the black box event's name */
    inline const char* code(Problem p){
        static const char* const CODES[PROBLEM_COUNT] = {"lowMemory", "wifiStarved", "wifiDown", "sdMissing", "sdErrors",
                "blackboxDropping", "imu", "batteryLow", "overruns", "controllerLost", "servosOff", "restarted"};
        return p < PROBLEM_COUNT ? CODES[p] : "?";
    }

    /** Why the board started, when it was not a plain power on / the reset button (esp_reset_reason) */
    enum RestartReason : uint8_t { RESTART_NONE, RESTART_BROWNOUT, RESTART_PANIC, RESTART_WATCHDOG, RESTART_NO_MEMORY };

    /** Free heap below this (MALLOC_CAP_8BIT) or its largest block below LOW_BLOCK: lowMemory, bytes */
    const uint32_t LOW_FREE = 12 * 1024;
    const uint32_t LOW_BLOCK = 6 * 1024;
    /**
     * The largest block below this: the Wi-Fi driver can't take in a frame (a receive buffer is ~1.6 KB, lwIP needs
     * more) - B32's dead Wi-Fi had 1-4 KB; bytes
     */
    const uint32_t STARVED_BLOCK = 4 * 1024;

    /** Onset times, s: how long a condition holds before it counts */
    const uint8_t LOW_MEMORY_S = 2, STARVED_S = 5, WIFI_DOWN_S = 10, IMU_S = 10, BATTERY_S = 2;
    /** A problem clears after its condition is gone this long, s */
    const uint8_t CLEAR_S = 3;
    /** A count that grew (SD errors, dropped records, overruns) counts for this long, s */
    const uint8_t RECENT_S = 10;
    /** Overruns: this many within RECENT_S (one now and then - a busy tick - is no problem) */
    const uint32_t OVERRUNS_MIN = 3;
    /** The restart reason shows this long after the boot, s */
    const uint8_t RESTARTED_S = 60;
    /** Self-repair (menu): starved this long -> the Wi-Fi restarts; still starved this long after that -> the board, s */
    const uint16_t REPAIR_WIFI_S = 10, REPAIR_BOARD_S = 20;

    /** What the monitor reads, once a second */
    struct Inputs{
        uint32_t heapFree = 0xFFFFFFFF, heapLargest = 0xFFFFFFFF;
        bool apRunning = true;
        bool sdAvailable = true;
        uint32_t sdErrors = 0;          // the black box's write errors since boot
        uint32_t blackboxDropped = 0;   // records it dropped since boot
        bool imuFound = true;
        bool imuLevelled = true;        // a level reference (stored or this power on's)
        bool imuCalFailed = false;      // the last calibration failed
        bool batteryLow = false;
        float batteryVolts = 0;
        uint32_t overruns = 0;
        bool controllerLost = false;
        bool servosOff = false;
        bool menu = true;               // no servo is driven: the self-repair may restart things
    };

    enum Repair : uint8_t { REPAIR_NONE, REPAIR_WIFI, REPAIR_BOARD };

    class Monitor{
    public:
        /** At boot, before the first update */
        void begin(RestartReason reason){
            *this = Monitor();
            restartReason = reason;
        }

        /** Once a second. @return the self-repair to do now (once each) */
        Repair update(const Inputs& in){
            seconds++;
            last = in;
            appearedMask = clearedMask = 0;
            if(seconds == 1){
                firstOverruns = in.overruns;   // the boot's own (a busy first tick) are no news
            }
            uint32_t base = seconds > RECENT_S ? overrunHistory[seconds % RECENT_S] : firstOverruns;
            recentOverruns = in.overruns > base ? in.overruns - base : 0;
            overrunHistory[seconds % RECENT_S] = in.overruns;
            set(LOW_MEMORY, in.heapFree < LOW_FREE || in.heapLargest < LOW_BLOCK, LOW_MEMORY_S);
            set(WIFI_STARVED, in.heapLargest < STARVED_BLOCK, STARVED_S);
            set(WIFI_DOWN, !in.apRunning, WIFI_DOWN_S);
            set(SD_MISSING, !in.sdAvailable, 0);
            set(SD_ERRORS, grew(in.sdErrors, sdErrorsAt, sdErrorsSeen), 0);
            set(BLACKBOX_DROPPING, grew(in.blackboxDropped, droppedAt, droppedSeen), 0);
            set(IMU, !in.imuFound || (!in.imuLevelled && in.imuCalFailed), IMU_S);
            set(BATTERY_LOW, in.batteryLow, BATTERY_S);
            set(OVERRUNS, recentOverruns >= OVERRUNS_MIN, 0);
            set(CONTROLLER_LOST, in.controllerLost, 0);
            set(SERVOS_OFF, in.servosOff, 0);
            set(RESTARTED, restartReason != RESTART_NONE && seconds <= RESTARTED_S, 0);
            return repair(in);
        }

        /** The active problems, a bit per Problem */
        uint32_t active() const { return activeMask; }
        bool isActive(Problem p) const { return activeMask & (1u << p); }
        int count() const {
            int n = 0;
            for(uint32_t m = activeMask; m; m &= m - 1){
                n++;
            }
            return n;
        }
        /** A problem appeared since the last call (the popup opens) */
        bool takeAppeared(){
            bool a = appeared;
            appeared = false;
            return a;
        }
        /** Problems that appeared / cleared at the last update (the black box's events) */
        uint32_t appearedNow() const { return appearedMask; }
        uint32_t clearedNow() const { return clearedMask; }

        /** One line for the OLED (<= 21 characters at 6 px), with the numbers of the last update */
        void describe(Problem p, char* out, size_t size) const {
            switch(p){
                case LOW_MEMORY: snprintf(out, size, "MEMORY %uK blk %uK", (unsigned)(last.heapFree / 1024),
                                          (unsigned)(last.heapLargest / 1024)); break;
                case WIFI_STARVED: snprintf(out, size, "WIFI STUCK: NO MEMORY"); break;
                case WIFI_DOWN: snprintf(out, size, "WIFI AP NOT RUNNING"); break;
                case SD_MISSING: snprintf(out, size, "NO SD CARD"); break;
                case SD_ERRORS: snprintf(out, size, "SD ERRORS %u", (unsigned)last.sdErrors); break;
                case BLACKBOX_DROPPING: snprintf(out, size, "BB DROPPED %u", (unsigned)last.blackboxDropped); break;
                case IMU: snprintf(out, size, !last.imuFound ? "IMU NOT FOUND" : "IMU NOT LEVELLED"); break;
                case BATTERY_LOW: snprintf(out, size, "BATTERY LOW %.2fV", last.batteryVolts); break;
                case OVERRUNS: snprintf(out, size, "SLOW TICKS %u/%us", (unsigned)recentOverruns,
                                        (unsigned)RECENT_S); break;
                case CONTROLLER_LOST: snprintf(out, size, "CONTROLLER LOST"); break;
                case SERVOS_OFF: snprintf(out, size, "SERVOS OFF: TIPPED"); break;
                case RESTARTED: snprintf(out, size, "RESTARTED: %s", restartText(restartReason)); break;
                default: snprintf(out, size, "?"); break;
            }
        }

        static const char* restartText(RestartReason r){
            switch(r){
                case RESTART_BROWNOUT: return "LOW POWER";
                case RESTART_PANIC: return "CRASH";
                case RESTART_WATCHDOG: return "WATCHDOG";
                case RESTART_NO_MEMORY: return "NO MEMORY";
                default: return "-";
            }
        }

    private:
        Inputs last;
        uint32_t seconds = 0;
        uint32_t activeMask = 0, appearedMask = 0, clearedMask = 0;
        bool appeared = false;
        /** Per problem: seconds its condition has held / been gone */
        uint16_t heldS[PROBLEM_COUNT] = {}, goneS[PROBLEM_COUNT] = {};
        RestartReason restartReason = RESTART_NONE;
        /** The counts at the last growth and when it was (seconds) */
        uint32_t sdErrorsSeen = 0, sdErrorsAt = 0, droppedSeen = 0, droppedAt = 0;
        /** Overruns at each of the last RECENT_S seconds (a ring), at the first update, within RECENT_S */
        uint32_t overrunHistory[RECENT_S] = {};
        uint32_t firstOverruns = 0, recentOverruns = 0;
        /** Self-repair: when the Wi-Fi was restarted (seconds, 0 = not yet in this starvation) */
        uint32_t wifiRestartedAt = 0;
        bool boardRestartAsked = false;

        void set(Problem p, bool condition, uint8_t onsetS){
            uint32_t bit = 1u << p;
            if(condition){
                goneS[p] = 0;
                if(heldS[p] < 0xFFFF){
                    heldS[p]++;
                }
                if(!(activeMask & bit) && heldS[p] > onsetS){
                    activeMask |= bit;
                    appearedMask |= bit;
                    appeared = true;
                }
            }else{
                heldS[p] = 0;
                if(goneS[p] < 0xFFFF){
                    goneS[p]++;
                }
                if((activeMask & bit) && goneS[p] >= CLEAR_S){
                    activeMask &= ~bit;
                    clearedMask |= bit;
                }
            }
        }

        /** The count grew within RECENT_S (the first update only takes it in: what happened before is no news) */
        bool grew(uint32_t count, uint32_t& at, uint32_t& seen){
            if(seconds == 1){
                seen = count;
                return false;
            }
            if(count > seen){
                seen = count;
                at = seconds;
            }
            return at != 0 && seconds - at < RECENT_S;
        }

        Repair repair(const Inputs& in){
            if(!isActive(WIFI_STARVED)){
                wifiRestartedAt = 0;
                boardRestartAsked = false;
                return REPAIR_NONE;
            }
            if(!in.menu){
                return REPAIR_NONE;   // the robot may be standing: only the popup
            }
            if(wifiRestartedAt == 0){
                if(heldS[WIFI_STARVED] >= REPAIR_WIFI_S){
                    wifiRestartedAt = seconds;
                    return REPAIR_WIFI;
                }
            }else if(!boardRestartAsked && seconds - wifiRestartedAt >= REPAIR_BOARD_S){
                boardRestartAsked = true;
                return REPAIR_BOARD;
            }
            return REPAIR_NONE;
        }
    };
}

#endif
