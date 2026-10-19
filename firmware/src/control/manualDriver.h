#ifndef MANUAL_DRIVER_H2S_H
#define MANUAL_DRIVER_H2S_H

#include <stdint.h>
#include <math.h>
#include "gaitDriver.h"
#include "telemetry.h"

/*
 * Manual mode (BoardMode::MANUAL): the legs where the remote (the simulator) puts them - geometric joint
 * angles of every leg, no gait and no balance: a puppet. Starts holding the pose the robot is in. Only
 * protections: a joint turns at most JOINT_SPEED (a slider jump must not snap a servo; the joints of a leg
 * move together and arrive at once - the longest way sets the pace), a leg whose angles
 * the servos can't reach is not moved, a pose older than TIMEOUT_MS holds where the legs are.
 *
 * Back to walking: the gait's planner was frozen meanwhile - the legs step back to where it had them, one
 * at a time, the foot lifted RETURN_LIFT (a standing robot does not drop, no foot slides), then the gait
 * goes on. No Arduino dependencies, unit tested on the host.
 */
namespace Manual {

    using GaitDriver::LEG_COUNT;
    using GaitDriver::MAX_COMMANDS;

    /** Fastest joint turn, rad/s (120 deg/s - the servos do ~460 without load) */
    const float JOINT_SPEED = 2.0943951f;
    /** A pose this old holds the legs where they are, ms */
    const uint32_t TIMEOUT_MS = 500;
    /** Back to walking: foot lift and duration of each leg's step, mm and s */
    const float RETURN_LIFT = 15.0f;
    const float RETURN_STEP_TIME = 0.6f;
    /** A leg this close to where the gait had it does not step back, mm */
    const float RETURN_SKIP = 1.0f;
    /** The legs step back alternating sides (planner order LF, LM, LB, RB, RM, RF) */
    const int RETURN_ORDER[LEG_COUNT] = {0, 3, 1, 4, 2, 5};

    /** From the remote: geometric joint angles, planner legs in order, coxa / femur / tibia, rad */
    struct Pose{
        float joints[LEG_COUNT * 3] = {};
        uint32_t receivedMs = 0;
    };

    class Driver{
    public:
        Driver(const int (*servoIds)[3], const LegMath::Calibration* calibrations, const int* firmwareLeg,
               const Gait::LegKinematics& kinematics)
            : servoIds(servoIds), calibrations(calibrations), firmwareLeg(firmwareLeg), kinematics(kinematics){}

        /** Hold these angles (planner legs) - the pose the robot is in */
        void begin(const Gait::JointAngles* start){
            for(int i = 0; i < LEG_COUNT; i++){
                current[i] = start[i];
                target[i] = start[i];
            }
            active = true;
            returnStep = -1;
        }

        void stop(){
            active = false;
            returnStep = -1;
        }

        bool isActive() const { return active; }
        /** Stepping back to the gait's pose */
        bool isReturning() const { return active && returnStep >= 0 && returnStep < LEG_COUNT; }
        /** The return finished - the gait can go on */
        bool isReturned() const { return active && returnStep >= LEG_COUNT; }

        /** Step back to these angles (the gait's), one leg at a time */
        void startReturn(const Gait::JointAngles* to){
            for(int i = 0; i < LEG_COUNT; i++){
                returnTo[i] = to[i];
            }
            returnStep = 0;
            nextReturnLeg();
        }

        /**
         * One control tick: up to MAX_COMMANDS servo channel / angle pairs.
         * @param pose  the remote's latest pose (nullptr = none), fresh = received within TIMEOUT_MS
         */
        int tick(const Pose* pose, bool fresh, float dt, int* ids, float* angles){
            if(!active){
                return 0;
            }
            if(isReturning()){
                returnTick(dt);
            }else if(!isReturned()){
                if(pose != nullptr && fresh){
                    setTarget(*pose);
                }else{
                    // nobody is setting the legs: they stay where they are
                    for(int i = 0; i < LEG_COUNT; i++){
                        target[i] = current[i];
                    }
                }
                // the joint with the longest way turns at JOINT_SPEED, the others proportionally slower: all
                // three arrive together (each at its own limit, the femur finished first and then the tibia)
                float step = JOINT_SPEED * dt;
                for(int i = 0; i < LEG_COUNT; i++){
                    float dc = target[i].coxa - current[i].coxa;
                    float df = target[i].femur - current[i].femur;
                    float dtb = target[i].tibia - current[i].tibia;
                    float longest = fmaxf(fabsf(dc), fmaxf(fabsf(df), fabsf(dtb)));
                    if(longest <= step){
                        current[i] = target[i];
                    }else{
                        float part = step / longest;
                        current[i].set(current[i].coxa + dc * part, current[i].femur + df * part,
                                       current[i].tibia + dtb * part);
                    }
                }
            }
            int count = 0;
            invalidLegs = 0;
            for(int i = 0; i < LEG_COUNT; i++){
                ServoAngles servo;
                if(!GaitDriver::jointsToServos(current[i], i, calibrations, firmwareLeg, servo)){
                    invalidLegs |= 1 << i;   // never expected - targets are checked; the leg holds
                    continue;
                }
                const float command3[3] = {servo.coxa, servo.femur, servo.tibia};
                for(int j = 0; j < 3; j++){
                    ids[count] = servoIds[firmwareLeg[i]][j];
                    angles[count] = command3[j];
                    count++;
                }
            }
            return count;
        }

        const Gait::JointAngles& getJoints(int i) const { return current[i]; }
        int getInvalidLegs() const { return invalidLegs; }

        /** What the last tick commanded; the body pose is the frozen gait's */
        void fillTelemetry(Control::TelemetrySample& sample, uint32_t nowMs, const Gait::BodyPose& pose) const{
            sample.ms = nowMs;
            sample.swinging = isReturning() ? 1 << RETURN_ORDER[returnStep] : 0;
            sample.driven = 0;
            for(int i = 0; i < LEG_COUNT; i++){
                if(!(invalidLegs & (1 << i))){
                    sample.driven |= 1 << i;
                }
                sample.joints[i * 3] = current[i].coxa;
                sample.joints[i * 3 + 1] = current[i].femur;
                sample.joints[i * 3 + 2] = current[i].tibia;
            }
            sample.pose[0] = pose.x;
            sample.pose[1] = pose.y;
            sample.pose[2] = pose.z;
            sample.pose[3] = pose.yaw;
            sample.pose[4] = pose.roll;
            sample.pose[5] = pose.pitch;
        }

    private:
        const int (*servoIds)[3];
        const LegMath::Calibration* calibrations;
        const int* firmwareLeg;
        const Gait::LegKinematics& kinematics;
        bool active = false;
        Gait::JointAngles current[LEG_COUNT];
        Gait::JointAngles target[LEG_COUNT];
        int invalidLegs = 0;
        /** Return: index into RETURN_ORDER (-1 = not returning, LEG_COUNT = done), time in the step, s */
        int returnStep = -1;
        float returnTime = 0;
        Gait::JointAngles returnTo[LEG_COUNT];
        Gait::JointAngles returnFrom;
        float footFrom[3], footTo[3];

        /** The remote's angles; a leg the servos can't put there keeps its last target */
        void setTarget(const Pose& pose){
            for(int i = 0; i < LEG_COUNT; i++){
                Gait::JointAngles wanted;
                wanted.set(pose.joints[i * 3], pose.joints[i * 3 + 1], pose.joints[i * 3 + 2]);
                ServoAngles servo;
                if(GaitDriver::jointsToServos(wanted, i, calibrations, firmwareLeg, servo)){
                    target[i] = wanted;
                }
            }
        }

        /** The next leg that is away from where the gait had it (returnStep = LEG_COUNT when none is) */
        void nextReturnLeg(){
            for(; returnStep < LEG_COUNT; returnStep++){
                int i = RETURN_ORDER[returnStep];
                kinematics.forward(current[i], footFrom);
                kinematics.forward(returnTo[i], footTo);
                float dx = footTo[0] - footFrom[0], dy = footTo[1] - footFrom[1], dz = footTo[2] - footFrom[2];
                if(dx * dx + dy * dy + dz * dz > RETURN_SKIP * RETURN_SKIP){
                    returnFrom = current[i];
                    returnTime = 0;
                    return;
                }
                current[i] = returnTo[i];
            }
        }

        /** Step of the returning leg: straight above the floor (smoothstep), lifted 4 s (1 - s) x RETURN_LIFT */
        void returnTick(float dt){
            int i = RETURN_ORDER[returnStep];
            returnTime += dt;
            float s = returnTime / RETURN_STEP_TIME;
            if(s >= 1){
                current[i] = returnTo[i];
                returnStep++;
                nextReturnLeg();
                return;
            }
            float e = s * s * (3 - 2 * s);
            float x = footFrom[0] + (footTo[0] - footFrom[0]) * e;
            float y = footFrom[1] + (footTo[1] - footFrom[1]) * e;
            float z = footFrom[2] + (footTo[2] - footFrom[2]) * e + RETURN_LIFT * 4 * s * (1 - s);
            Gait::JointAngles joint;
            ServoAngles servo;
            if(kinematics.inverse(x, y, z, joint) && GaitDriver::jointsToServos(joint, i, calibrations, firmwareLeg, servo)){
                current[i] = joint;
            }else{
                // out of reach on the way: straight through the joint angles
                current[i].set(returnFrom.coxa + (returnTo[i].coxa - returnFrom.coxa) * e,
                               returnFrom.femur + (returnTo[i].femur - returnFrom.femur) * e,
                               returnFrom.tibia + (returnTo[i].tibia - returnFrom.tibia) * e);
            }
        }
    };
}

#endif
