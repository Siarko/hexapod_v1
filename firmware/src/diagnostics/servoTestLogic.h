#ifndef SERVO_TEST_LOGIC_H2S_H
#define SERVO_TEST_LOGIC_H2S_H

#include <math.h>
#include <stdint.h>
#include "../hardware/servoMath.h"

/*
 * Servo test mode state machine - no Arduino dependencies, unit tested on the host.
 *
 * LEFT/RIGHT select the leg, UP/DOWN the joint (coxa, femur, tibia or the whole leg),
 * PRESS starts/stops a slow sweep around the middle of the servo travel.
 * Changing the selection stops the sweep. A stopped servo is not sent anything new,
 * so it keeps the last position; servos never touched since boot get no signal at all.
 */
namespace ServoTest {

    enum Button { NONE = 0, PRESS, UP, DOWN, LEFT, RIGHT };
    enum Joint { COXA = 0, FEMUR = 1, TIBIA = 2, WHOLE_LEG = 3 };

    const int LEG_COUNT = 6;
    const int JOINT_OPTIONS = 4;

    /** Sweep amplitude around the centre, degrees */
    const float AMPLITUDE_DEG = 20.0f;
    /** Full sweep cycle, ms - slow enough to watch and to stop in time */
    const uint32_t PERIOD_MS = 4000;
    /** Middle of the servo travel: furthest from both end stops */
    const float CENTER_DEG = ServoMath::RANGE_DEG / 2.0f;

    inline const char* jointName(Joint joint){
        switch(joint){
            case COXA: return "COXA";
            case FEMUR: return "FEMUR";
            case TIBIA: return "TIBIA";
            default: return "WHOLE LEG";
        }
    }

    class Logic{
    public:
        /** @param servoIds [leg][coxa, femur, tibia] servo channel numbers */
        explicit Logic(const int (*servoIds)[3]) : servoIds(servoIds){}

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

        /**
         * Servos to drive now. Writes up to 3 channel/angle pairs.
         * @return how many servos to drive - 0 when stopped (they keep their last position)
         */
        int commands(uint32_t nowMs, int* ids, float* angles){
            if(!running){
                return 0;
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
        /** Servo channel of the selected joint, -1 for the whole leg */
        int selectedServo() const { return joint == WHOLE_LEG ? -1 : servoIds[leg][joint]; }

    private:
        const int (*servoIds)[3];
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
    };
}

#endif
