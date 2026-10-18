#ifndef GAIT_DRIVER_H2S_H
#define GAIT_DRIVER_H2S_H

#include <stdint.h>
#include "command.h"
#include "../gait/gaitPlanner.h"
#include "../gait/servoLimits.h"
#include "../leg/legMath.h"

/*
 * Remote command -> gait planner -> servo commands. No Arduino dependencies, unit tested on the host.
 *
 * Body frame of the planner on the robot: +Y forward, +X right, Z up (right handed - a growing coxa
 * angle turns counter-clockwise seen from above, as the servo directions are calibrated).
 * Joysticks (like the simulator): left = walk (x right, y forward), right x = turn (right = clockwise),
 * right y = body height.
 * Start: legs go to the neutral pose of START_HEIGHT one after another (no current spike, no jump of the
 * whole robot), only then does the planner run.
 */
namespace GaitDriver {

    /**
     * Walking speed with the left stick fully out, any direction, mm/s. The planner keeps up up to about
     * this when walking straight; walking and turning at once can make it stall from ~60 mm/s (the body
     * stops, the legs step in place until the command changes) - see docs/gait.md.
     */
    const float MAX_SPEED = 160.0f;
    /** Lowest speed limit the remote can set, mm/s */
    const float MIN_SPEED_LIMIT = 20.0f;
    const float MAX_YAW_RATE = 0.6f;       // rad/s
    const float MAX_HEIGHT_RATE = 20.0f;   // mm/s
    /** Joystick values within +-DEADZONE count as 0 - a released web joystick may not return exactly 0 */
    const int DEADZONE = 5;
    /** Body height at start, mm */
    const float START_HEIGHT = 30.0f;
    /** Delay between legs when going to the start pose, ms */
    const uint32_t START_STAGGER_MS = 300;
    const int LEG_COUNT = Gait::RobotGeometry::LEG_COUNT;
    const int MAX_COMMANDS = LEG_COUNT * 3;

    struct Velocity{
        float vx = 0, vy = 0, vz = 0, yawRate = 0;
    };

    inline float axis(int value){
        if(value > -DEADZONE && value < DEADZONE){
            return 0;
        }
        return (float)value / Control::AXIS_MAX;
    }

    /** Walking speed at full stick: the remote's slider within MIN_SPEED_LIMIT..MAX_SPEED, MAX_SPEED if not set */
    inline float speedLimit(const Control::Command& command){
        if(command.maxSpeed <= 0){
            return MAX_SPEED;
        }
        float limit = (float)command.maxSpeed;
        return limit < MIN_SPEED_LIMIT ? MIN_SPEED_LIMIT : limit > MAX_SPEED ? MAX_SPEED : limit;
    }

    inline Velocity fromCommand(const Control::Command& command){
        Velocity v;
        float limit = speedLimit(command);
        v.vx = axis(command.leftX) * limit;
        v.vy = axis(command.leftY) * limit;
        // the web joystick is square (x and y both reach 100 in a corner): limit the speed, not each axis
        float speed = sqrtf(v.vx * v.vx + v.vy * v.vy);
        if(speed > limit){
            v.vx *= limit / speed;
            v.vy *= limit / speed;
        }
        v.vz = axis(command.rightY) * MAX_HEIGHT_RATE;
        v.yawRate = -axis(command.rightX) * MAX_YAW_RATE;
        return v;
    }

    class Driver{
    public:
        /**
         * @param servoIds     [firmware leg][coxa, femur, tibia] servo channels
         * @param calibrations per firmware leg
         * @param firmwareLeg  firmware leg index (0-5) of each planner leg (Gait::RobotGeometry::LEGS order)
         */
        Driver(const int (*servoIds)[3], const LegMath::Calibration* calibrations, const int* firmwareLeg)
            : servoIds(servoIds), calibrations(calibrations), firmwareLeg(firmwareLeg),
              kinematics(Gait::RobotGeometry::COXA_LENGTH, Gait::RobotGeometry::FEMUR_LENGTH, Gait::RobotGeometry::TIBIA_LENGTH),
              planner(kinematics, Gait::RobotGeometry::LEGS, limits, LEG_COUNT){}

        /** Start (again): servo limits from the calibration, stand at START_HEIGHT. @return false if impossible */
        bool begin(uint32_t nowMs){
            updateLimits();
            startMs = nowMs;
            started = planner.reset(START_HEIGHT);
            return started;
        }

        /** The calibration changed - the planner must use the new servo travel */
        void updateLimits(){
            for(int i = 0; i < LEG_COUNT; i++){
                limits[i] = Gait::limitsFromCalibration(calibrations[firmwareLeg[i]], Gait::RobotGeometry::LEGS[i]);
            }
        }

        /**
         * One control tick: writes up to MAX_COMMANDS servo channel/angle pairs.
         * @return how many servos to drive
         */
        int tick(const Control::Command& command, float dt, uint32_t nowMs, int* ids, float* angles){
            if(!started){
                return 0;
            }
            posedLegs = (int)((nowMs - startMs) / START_STAGGER_MS) + 1;
            if(posedLegs >= LEG_COUNT){
                posedLegs = LEG_COUNT;
                Velocity v = fromCommand(command);
                planner.tick(dt, v.vx, v.vy, v.vz, v.yawRate);
            }
            invalidLegs = 0;
            int count = 0;
            for(int i = 0; i < posedLegs; i++){
                ServoAngles servo;
                if(!servoAngles(i, servo)){
                    // never expected - the planner stays within the limits; the leg holds its position
                    invalidLegs |= 1 << i;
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

        /** Servo commands of planner leg i for its current foot position */
        bool servoAngles(int i, ServoAngles& out){
            const float* foot = planner.getFootInLegFrame(i);
            Gait::JointAngles joint;
            if(!kinematics.inverse(foot[0], foot[1], foot[2], joint)){
                return false;
            }
            Gait::JointAngles firmware = Gait::toFirmwareAngles(joint, Gait::RobotGeometry::LEGS[i]);
            return LegMath::toServoAngles(firmware.coxa, firmware.femur, firmware.tibia, calibrations[firmwareLeg[i]], out);
        }

        const Gait::GaitPlanner& getPlanner() const { return planner; }
        bool isStarted() const { return started; }
        /** All legs in the start pose, the planner follows the commands */
        bool isRunning() const { return started && posedLegs >= LEG_COUNT; }
        /** Bit i set = planner leg i was not driven in the last tick */
        int getInvalidLegs() const { return invalidLegs; }

    private:
        const int (*servoIds)[3];
        const LegMath::Calibration* calibrations;
        const int* firmwareLeg;
        Gait::LegKinematics kinematics;
        Gait::JointLimits limits[LEG_COUNT];
        Gait::GaitPlanner planner;
        bool started = false;
        uint32_t startMs = 0;
        int posedLegs = 0;
        int invalidLegs = 0;
    };
}

#endif
