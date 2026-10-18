#ifndef SERVO_TEST_LOGIC_H2S_H
#define SERVO_TEST_LOGIC_H2S_H

#include <math.h>
#include <stdint.h>
#include "../hardware/servoMath.h"
#include "../leg/legMath.h"
#include "buttonEvents.h"

/*
 * Servo test mode state machine - no Arduino dependencies, unit tested on the host.
 *
 * LEFT/RIGHT select the leg, UP/DOWN the joint (coxa, femur, tibia or the whole leg),
 * PRESS starts/stops a slow sweep around the middle of the servo travel - raw servo commands, no
 * calibration involved.
 * The last UP/DOWN option, CAL POSE, puts every leg into a reference pose computed with the calibration
 * (offsets and directions, the same path the kinematics use): coxa at 0, femur level, tibia vertical.
 * Legs are posed one after another to avoid a current spike from 18 servos starting at once.
 * Changing the selection stops the sweep. A stopped servo is not sent anything new,
 * so it keeps the last position; servos never touched since boot get no signal at all.
 */
namespace ServoTest {

    using Buttons::Button;
    using Buttons::NONE;
    using Buttons::PRESS;
    using Buttons::UP;
    using Buttons::DOWN;
    using Buttons::LEFT;
    using Buttons::RIGHT;
    enum Joint { COXA = 0, FEMUR = 1, TIBIA = 2, WHOLE_LEG = 3, CAL_POSE = 4 };

    const int LEG_COUNT = 6;
    const int JOINT_OPTIONS = 5;
    /** Most servo commands commands() can produce at once */
    const int MAX_COMMANDS = LEG_COUNT * 3;

    /** Sweep amplitude around the centre, degrees */
    const float AMPLITUDE_DEG = 20.0f;
    /** Full sweep cycle, ms - slow enough to watch and to stop in time */
    const uint32_t PERIOD_MS = 4000;
    /** Middle of the servo travel: furthest from both end stops */
    const float CENTER_DEG = ServoMath::RANGE_DEG / 2.0f;

    /** Reference pose (geometric angles, radians): coxa at its zero, femur level, tibia vertical */
    const float CAL_COXA = 0.0f;
    const float CAL_FEMUR = 0.0f;
    const float CAL_TIBIA = (float)M_PI / 2.0f;
    /** Delay between legs when going to the reference pose, ms */
    const uint32_t CAL_STAGGER_MS = 400;

    inline const char* jointName(Joint joint){
        switch(joint){
            case COXA: return "COXA";
            case FEMUR: return "FEMUR";
            case TIBIA: return "TIBIA";
            case WHOLE_LEG: return "WHOLE LEG";
            default: return "CAL POSE";
        }
    }

    class Logic{
    public:
        /**
         * @param servoIds     [leg][coxa, femur, tibia] servo channel numbers
         * @param calibrations per leg, used by CAL POSE only
         */
        Logic(const int (*servoIds)[3], const LegMath::Calibration* calibrations)
            : servoIds(servoIds), calibrations(calibrations){}

        void onButton(Button button, uint32_t nowMs){
            switch(button){
                case PRESS:
                    running = !running;
                    startMs = nowMs;
                    break;
                case LEFT:
                    select((leg + LEG_COUNT - 1) % LEG_COUNT, joint);
                    break;
                case RIGHT:
                    select((leg + 1) % LEG_COUNT, joint);
                    break;
                case UP:
                    select(leg, (Joint)((joint + JOINT_OPTIONS - 1) % JOINT_OPTIONS));
                    break;
                case DOWN:
                    select(leg, (Joint)((joint + 1) % JOINT_OPTIONS));
                    break;
                default:
                    break;
            }
        }

        /** Stop the sweep / pose, the servos keep their position */
        void stop(){
            running = false;
        }

        /**
         * Servos to drive now. Writes up to MAX_COMMANDS channel/angle pairs.
         * @return how many servos to drive - 0 when stopped (they keep their last position)
         */
        int commands(uint32_t nowMs, int* ids, float* angles){
            if(!running){
                return 0;
            }
            if(joint == CAL_POSE){
                return calPoseCommands(nowMs, ids, angles);
            }
            lastAngle = angleAt(nowMs);
            int count = 0;
            for(int j = 0; j < 3; j++){
                if(joint == WHOLE_LEG || joint == j){
                    ids[count] = servoIds[leg][j];
                    angles[count] = lastAngle;
                    count++;
                }
            }
            return count;
        }

        float angleAt(uint32_t nowMs) const {
            float phase = (float)((nowMs - startMs) % PERIOD_MS) / PERIOD_MS;
            return CENTER_DEG + AMPLITUDE_DEG * sinf(phase * 2.0f * (float)M_PI);
        }

        int getLeg() const { return leg; }
        Joint getJoint() const { return joint; }
        bool isRunning() const { return running; }
        /** Angle sent last (degrees), NAN before the first sweep */
        float getLastAngle() const { return lastAngle; }
        /** Servo channel of the selected joint, -1 for the whole leg / all legs */
        int selectedServo() const { return joint >= WHOLE_LEG ? -1 : servoIds[leg][joint]; }
        /** CAL POSE: how many legs have been posed so far */
        int getPosedLegs() const { return posedLegs; }
        /** CAL POSE: bit i set = leg i could not be posed (calibration puts a joint out of servo travel) */
        int getInvalidLegs() const { return invalidLegs; }

    private:
        const int (*servoIds)[3];
        const LegMath::Calibration* calibrations;
        int posedLegs = 0;
        int invalidLegs = 0;
        int leg = 0;
        Joint joint = COXA;
        bool running = false;
        uint32_t startMs = 0;
        float lastAngle = NAN;

        void select(int newLeg, Joint newJoint){
            leg = newLeg;
            joint = newJoint;
            running = false;
        }

        int calPoseCommands(uint32_t nowMs, int* ids, float* angles){
            posedLegs = (int)((nowMs - startMs) / CAL_STAGGER_MS) + 1;
            if(posedLegs > LEG_COUNT){
                posedLegs = LEG_COUNT;
            }
            invalidLegs = 0;
            int count = 0;
            for(int l = 0; l < posedLegs; l++){
                ServoAngles servo;
                if(!LegMath::toServoAngles(CAL_COXA, CAL_FEMUR, CAL_TIBIA, calibrations[l], servo)){
                    invalidLegs |= 1 << l;
                    continue;
                }
                const float pose[3] = {servo.coxa, servo.femur, servo.tibia};
                for(int j = 0; j < 3; j++){
                    ids[count] = servoIds[l][j];
                    angles[count] = pose[j];
                    count++;
                }
            }
            return count;
        }
    };
}

#endif
