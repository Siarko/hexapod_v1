#ifndef IMU_LEVEL_H2S_H
#define IMU_LEVEL_H2S_H

#include "imuFrame.h"

/*
 * The IMU's level calibration (no Arduino - host tested): the robot lying on its belly on a level floor, still; the up
 * vector averaged over MEASURE_MS becomes the level reference (ImuFrame::Level). The caller checks that the robot lies
 * (the menu, or walk mode lying) and feeds the readings without the old reference. Manual (the remote's imuLevel:
 * stored in NVS) or automatic (the first time the robot lies in walk mode after power on - user, 2026-10-25: before it
 * stands up it can be taken to lie on a level floor; only for this power on, and only near vertical: AUTO_MAX_TILT).
 */
namespace ImuLevel {

    const uint32_t MEASURE_MS = 1000;
    /** Moving faster than this (any axis) spoils the measurement, rad/s (3 deg/s) */
    const float STILL_RATE = 0.05235988f;
    /** A reference tilted more than this is not a level floor or not lying on the belly, rad (15 deg) */
    const float MAX_TILT = 0.2617994f;
    /** The automatic one only this near vertical (the board's own tilt is ~2.3 deg): on a slope the old one stays, rad */
    const float AUTO_MAX_TILT = 0.0872665f;
    /** At least this many readings in MEASURE_MS (50 a second expected) */
    const int MIN_READINGS = 25;

    enum State : uint8_t { IDLE = 0, MEASURING = 1, DONE = 2, FAILED = 3 };
    enum Reason : uint8_t { NONE = 0, NOT_LYING = 1, MOVING = 2, NOT_FLAT = 3, NO_IMU = 4, NOT_SAVED = 5 };

    inline const char* stateName(State s){
        switch(s){
            case MEASURING: return "measuring";
            case DONE: return "done";
            case FAILED: return "failed";
            default: return "idle";
        }
    }

    inline const char* reasonName(Reason r){
        switch(r){
            case NOT_LYING: return "notLying";
            case MOVING: return "moving";
            case NOT_FLAT: return "notFlat";
            case NO_IMU: return "noImu";
            case NOT_SAVED: return "notSaved";
            default: return "";
        }
    }

    class Calibration{
    public:
        State state = IDLE;
        Reason reason = NONE;
        /** DONE: the new reference (the caller stores it, NOT_SAVED if it can't) */
        ImuFrame::Level result;
        /** The automatic calibration (AUTO_MAX_TILT; not stored) */
        bool automatic = false;

        void start(uint32_t nowMs, bool isAutomatic = false){
            automatic = isAutomatic;
            state = MEASURING;
            reason = NONE;
            startMs = nowMs;
            readings = 0;
            sum[0] = sum[1] = sum[2] = 0;
        }

        void fail(Reason why){
            state = FAILED;
            reason = why;
        }

        /**
         * One tick while MEASURING. @param body the reading without the level reference (nullptr / not valid: none
         * this tick). @return true when the state changed to DONE or FAILED
         */
        bool feed(const ImuFrame::Body* body, uint32_t nowMs){
            if(state != MEASURING){
                return false;
            }
            if(body != nullptr && body->valid){
                if(fabsf(body->rollRate) > STILL_RATE || fabsf(body->pitchRate) > STILL_RATE
                        || fabsf(body->yawRate) > STILL_RATE){
                    fail(MOVING);
                    return true;
                }
                for(int i = 0; i < 3; i++){
                    sum[i] += body->up[i];
                }
                readings++;
            }
            if(nowMs - startMs < MEASURE_MS){
                return false;
            }
            if(readings < MIN_READINGS){
                fail(NO_IMU);
                return true;
            }
            float up[3] = {sum[0] / readings, sum[1] / readings, sum[2] / readings};
            float n = sqrtf(up[0] * up[0] + up[1] * up[1] + up[2] * up[2]);
            if(!(n > 0.5f) || acosf(fminf(1.0f, up[2] / n)) > (automatic ? AUTO_MAX_TILT : MAX_TILT)){
                fail(NOT_FLAT);
                return true;
            }
            result = ImuFrame::levelFrom(up);
            state = DONE;
            return true;
        }

    private:
        uint32_t startMs = 0;
        int readings = 0;
        float sum[3] = {0, 0, 0};
    };
}

namespace ImuLevel {

    /**
     * When the automatic calibration runs and STAND UP waits for it (user, 2026-10-25: before it stands up the robot can
     * be taken to lie level - standing up would spoil the measurement). The caller says whether the robot lies in walk
     * mode (`walkLying`), runs the Calibration and reports its end (`ended`).
     */
    class AutoLevel{
    public:
        /** Not before the DMP has settled after power on, ms since boot */
        static const uint32_t AFTER_MS = 5000;
        /** A spoilt one is tried again this soon - while STAND UP waits (the legs' first pose shakes the body) / else */
        static const uint32_t WAITING_RETRY_MS = 200;
        static const uint32_t RETRY_MS = 5000;
        /** STAND UP waits at most this long - then the robot stands with the reference it has */
        static const uint32_t HOLD_MAX_MS = 4000;

        /** This power on's has been done (or a manual one made it unnecessary) */
        bool done = false;

        /** @return true: start the automatic calibration now */
        bool shouldStart(bool walkLying, bool imuAvailable, bool measuring, uint32_t nowMs){
            if(done || !walkLying || !imuAvailable || measuring || nowMs < AFTER_MS){
                return false;
            }
            uint32_t retry = holding ? WAITING_RETRY_MS : RETRY_MS;
            if(tried && nowMs - triedMs < retry){
                return false;
            }
            tried = true;
            triedMs = nowMs;
            return true;
        }

        /**
         * The remote's STAND UP (`standUp`) this tick: @return true = hold it (the robot stays lying). Lying in walk
         * mode only, at most HOLD_MAX_MS from the first held tick
         */
        bool holdStandUp(bool standUp, bool walkLying, bool imuAvailable, uint32_t nowMs){
            bool hold = standUp && walkLying && imuAvailable && !done && (!holding || nowMs - heldSince < HOLD_MAX_MS);
            newlyHeld = hold && !holding;
            if(newlyHeld){
                holding = true;
                heldSince = nowMs;
            }
            if(!standUp || done){
                holding = false;   // a new wait the next STAND UP (after the 4 s it stays: no second wait meanwhile)
            }
            return hold;
        }

        /** The last holdStandUp started a wait (log it once) */
        bool startedHolding() const { return newlyHeld; }

    private:
        bool tried = false;
        uint32_t triedMs = 0;
        /** STAND UP waiting (or it waited its HOLD_MAX_MS) since heldSince */
        bool holding = false;
        uint32_t heldSince = 0;
        bool newlyHeld = false;
    };
}

#endif
