#ifndef CALIBRATION_LOGIC_H2S_H
#define CALIBRATION_LOGIC_H2S_H

#include <math.h>
#include <stdint.h>
#include "../hardware/servoMath.h"
#include "../leg/legMath.h"
#include "buttonEvents.h"

/*
 * Servo calibration state machine - no Arduino dependencies, unit tested on the host.
 *
 * Every leg is held in the reference pose computed with the calibration being edited: coxa straight out
 * along its mount direction, femur level, tibia vertical (pointing down). With correct offsets all six
 * legs look the same.
 * LEFT/RIGHT walk through the 18 joints (leg 1 coxa, femur, tibia, leg 2 coxa, ...); a newly selected
 * joint twitches once so it can be found. UP/DOWN move the selected joint by STEP_DEG in its geometric
 * direction (femur: up/down, tibia: foot towards/away from the body, coxa: counter-clockwise/clockwise
 * seen from above) by changing its offset. A change that would put the joint out of the servo travel
 * is refused (atLimit) - a horn that far off has to be re-seated by one spline tooth.
 * Calibrate the femur before the tibia: the tibia reference (vertical) assumes a level femur.
 * Legs are posed one after another to avoid a current spike from 18 servos starting at once.
 */
namespace ServoCal {

    using Buttons::Button;

    const int LEG_COUNT = 6;
    const int JOINT_COUNT = LEG_COUNT * 3;
    /** Most servo commands commands() can produce at once */
    const int MAX_COMMANDS = JOINT_COUNT;

    /** Adjustment per UP/DOWN event, degrees - about one PCA9685 tick (12 bit at 50 Hz) */
    const float STEP_DEG = 0.5f;
    /** Reference pose, geometric angles (radians) of coxa, femur, tibia */
    const float REFERENCE[3] = {0.0f, 0.0f, (float)M_PI / 2.0f};
    /** Delay between legs when going to the reference pose, ms */
    const uint32_t STAGGER_MS = 400;
    /** Twitch of a newly selected joint: amplitude (degrees) and duration */
    const float NUDGE_DEG = 6.0f;
    const uint32_t NUDGE_MS = 400;

    inline const char* jointName(int joint){
        switch(joint){
            case 0: return "COXA";
            case 1: return "FEMUR";
            default: return "TIBIA";
        }
    }

    class Logic{
    public:
        /**
         * @param servoIds     [leg][coxa, femur, tibia] servo channel numbers
         * @param calibrations per leg, edited in place
         */
        Logic(const int (*servoIds)[3], LegMath::Calibration* calibrations)
            : servoIds(servoIds), calibrations(calibrations){}

        /** Start posing the legs (again). Keeps the selection and the unsaved state */
        void start(uint32_t nowMs){
            startMs = nowMs;
            // twitch the selected joint once all legs are in place
            nudgeMs = nowMs + LEG_COUNT * STAGGER_MS;
            atLimit = false;
        }

        /** @return true if the offset of the selected joint changed */
        bool onButton(Button button, uint32_t nowMs){
            switch(button){
                case Buttons::LEFT:
                    select((selected + JOINT_COUNT - 1) % JOINT_COUNT, nowMs);
                    return false;
                case Buttons::RIGHT:
                    select((selected + 1) % JOINT_COUNT, nowMs);
                    return false;
                case Buttons::UP:
                    return step(STEP_DEG);
                case Buttons::DOWN:
                    return step(-STEP_DEG);
                default:
                    return false;
            }
        }

        /**
         * Servos to drive now: the reference pose of every leg posed so far. Writes up to MAX_COMMANDS
         * channel/angle pairs.
         */
        int commands(uint32_t nowMs, int* ids, float* angles){
            posedLegs = (int)((nowMs - startMs) / STAGGER_MS) + 1;
            if(posedLegs > LEG_COUNT){
                posedLegs = LEG_COUNT;
            }
            invalidLegs = 0;
            int count = 0;
            for(int l = 0; l < posedLegs; l++){
                float pose[3] = {REFERENCE[0], REFERENCE[1], REFERENCE[2]};
                ServoAngles servo;
                bool valid;
                if(l == getLeg()){
                    pose[getJoint()] += nudge(nowMs);
                    valid = toServo(calibrations[l], pose, servo);
                    if(!valid){
                        // no room for the twitch next to the end stop - hold still instead
                        pose[getJoint()] = REFERENCE[getJoint()];
                        valid = toServo(calibrations[l], pose, servo);
                    }
                }else{
                    valid = toServo(calibrations[l], pose, servo);
                }
                if(!valid){
                    invalidLegs |= 1 << l;
                    continue;
                }
                const float command[3] = {servo.coxa, servo.femur, servo.tibia};
                for(int j = 0; j < 3; j++){
                    ids[count] = servoIds[l][j];
                    angles[count] = command[j];
                    count++;
                }
            }
            return count;
        }

        int getLeg() const { return selected / 3; }
        /** 0 coxa, 1 femur, 2 tibia */
        int getJoint() const { return selected % 3; }
        /** Position in the walk through, 0..JOINT_COUNT-1 */
        int getIndex() const { return selected; }
        int getServo() const { return servoIds[getLeg()][getJoint()]; }
        /** Offset of the selected joint, degrees (the value in boardConfig.h's Board::LEGS) */
        float getOffsetDeg() const {
            return LegMath::offset(calibrations[getLeg()], getJoint()) * LegMath::RAD_TO_DEG_F;
        }
        /** Servo command of the selected joint in the reference pose, degrees; NAN if out of travel */
        float getCommandDeg() const {
            ServoAngles servo;
            if(!toServo(calibrations[getLeg()], REFERENCE, servo)){
                return NAN;
            }
            const float command[3] = {servo.coxa, servo.femur, servo.tibia};
            return command[getJoint()];
        }
        /** Offsets changed since the last markSaved() */
        bool isDirty() const { return dirty; }
        void markSaved(){ dirty = false; }
        /** The last UP/DOWN was refused: the joint is at the end of the servo travel */
        bool isAtLimit() const { return atLimit; }
        int getPosedLegs() const { return posedLegs; }
        /** Bit i set = leg i is not driven (its calibration puts a joint out of the servo travel) */
        int getInvalidLegs() const { return invalidLegs; }

    private:
        const int (*servoIds)[3];
        LegMath::Calibration* calibrations;
        int selected = 0;
        bool dirty = false;
        bool atLimit = false;
        uint32_t startMs = 0;
        uint32_t nudgeMs = 0;
        int posedLegs = 0;
        int invalidLegs = 0;

        static bool toServo(const LegMath::Calibration& c, const float pose[3], ServoAngles& out){
            return LegMath::toServoAngles(pose[0], pose[1], pose[2], c, out);
        }

        void select(int index, uint32_t nowMs){
            selected = index;
            nudgeMs = nowMs;
            atLimit = false;
        }

        /** Twitch of the selected joint: one smooth bump, radians */
        float nudge(uint32_t nowMs) const {
            int32_t elapsed = (int32_t)(nowMs - nudgeMs);
            if(elapsed < 0 || elapsed >= (int32_t)NUDGE_MS){
                return 0.0f;
            }
            return NUDGE_DEG * LegMath::DEG_TO_RAD_F * sinf((float)M_PI * elapsed / NUDGE_MS);
        }

        /** Move the selected joint by deltaDeg (geometric) in the reference pose */
        bool step(float deltaDeg){
            LegMath::Calibration changed = calibrations[getLeg()];
            LegMath::offset(changed, getJoint()) += LegMath::direction(changed, getJoint()) * deltaDeg * LegMath::DEG_TO_RAD_F;
            ServoAngles servo;
            if(!toServo(changed, REFERENCE, servo)){
                atLimit = true;
                return false;
            }
            calibrations[getLeg()] = changed;
            dirty = true;
            atLimit = false;
            // a step is visible by itself, no twitch on top of it
            nudgeMs = 0;
            return true;
        }
    };
}

#endif
