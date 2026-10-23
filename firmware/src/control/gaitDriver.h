#ifndef GAIT_DRIVER_H2S_H
#define GAIT_DRIVER_H2S_H

#include <stdint.h>
#include "command.h"
#include "telemetry.h"
#include "../gait/gaitPlanner.h"
#include "../gait/servoLimits.h"
#include "../gait/dance.h"
#include "../leg/legMath.h"

/*
 * Remote command -> gait planner -> servo commands. No Arduino dependencies, unit tested on the host.
 *
 * Body frame of the planner on the robot: +Y forward, +X right, Z up (right handed - a growing coxa
 * angle turns counter-clockwise seen from above, as the servo directions are calibrated).
 * Joysticks (user, 2026-10-19): left y = forward / back, left x = turn (right = clockwise); right x =
 * sideways (crab, right = +X), right y = body height. The walking speed vector (left y, right x) is limited
 * as a whole.
 * Start: legs go to the rest pose (lying on the belly) one after another - the servo positions are unknown
 * before, so this is the only unsmoothed move; no current spike from 18 servos at once. Then the planner
 * runs: the remote's ON stands the robot up (smoothly, to the stand height), OFF lays it down. A stale
 * command (lost connection) stops the robot but keeps its posture - a short Wi-Fi gap must not drop it.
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
    /** Foot lift the remote can set, mm (the planner lowers it where the servos don't allow it) */
    const float MIN_STEP_HEIGHT = 10.0f;
    const float MAX_STEP_HEIGHT = 40.0f;
    /** DANCE tempo when the remote sends none, beats per minute */
    const float DEFAULT_TEMPO = 120.0f;
    /** How often the highest possible lift is recomputed, ticks (~80 IK calls) */
    const int MAX_STEP_HEIGHT_PERIOD = 10;
    const float MAX_HEIGHT_RATE = 20.0f;   // mm/s
    /** Body tilt at full stick in stick mode TILT, rad (the planner's maxTilt) */
    const float MAX_TILT = (float)(20 * M_PI / 180);
    /** Joystick values within +-DEADZONE count as 0 - a released web joystick may not return exactly 0 */
    const int DEADZONE = 5;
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

    /** The remote's foot lift within MIN_STEP_HEIGHT..MAX_STEP_HEIGHT; 0 = not given */
    inline float stepHeight(const Control::Command& command){
        if(command.stepHeight <= 0){
            return 0;
        }
        float height = (float)command.stepHeight;
        return height < MIN_STEP_HEIGHT ? MIN_STEP_HEIGHT : height > MAX_STEP_HEIGHT ? MAX_STEP_HEIGHT : height;
    }

    /**
     * Servo commands for geometric joint angles of planner leg i (its mount, its firmware leg's calibration).
     * @return false if a servo can't go there - the leg must not be driven
     */
    inline bool jointsToServos(const Gait::JointAngles& joint, int i, const LegMath::Calibration* calibrations,
                               const int* firmwareLeg, ServoAngles& out){
        Gait::JointAngles firmware = Gait::toFirmwareAngles(joint, Gait::RobotGeometry::LEGS[i]);
        return LegMath::toServoAngles(firmware.coxa, firmware.femur, firmware.tibia, calibrations[firmwareLeg[i]], out);
    }

    struct Tilt{
        float roll = 0, pitch = 0;
    };

    /**
     * Stick mode TILT: right stick right = the right side down (roll), forward = the front down (pitch);
     * full deflection = the planner's largest tilt (20 deg), released = level
     */
    inline Tilt tiltFromCommand(const Control::Command& command){
        Tilt t;
        t.roll = axis(command.rightX) * MAX_TILT;
        t.pitch = -axis(command.rightY) * MAX_TILT;
        return t;
    }

    inline Velocity fromCommand(const Control::Command& command){
        Velocity v;
        float limit = speedLimit(command);
        v.vx = axis(command.rightX) * limit;   // crab
        v.vy = axis(command.leftY) * limit;
        // forward and sideways together (two sticks, or a square web joystick): limit the speed, not each axis
        float speed = sqrtf(v.vx * v.vx + v.vy * v.vy);
        if(speed > limit){
            v.vx *= limit / speed;
            v.vy *= limit / speed;
        }
        v.vz = axis(command.rightY) * MAX_HEIGHT_RATE;
        v.yawRate = -axis(command.leftX) * MAX_YAW_RATE;
        return v;
    }

    class Driver{
    public:
        /**
         * @param servoIds     [firmware leg][coxa, femur, tibia] servo channels
         * @param calibrations per firmware leg
         * @param firmwareLeg  firmware leg index (0-5) of each planner leg (Gait::RobotGeometry::LEGS order)
         */
        /**
         * @param restHeight  body height lying on the belly, mm
         * @param standHeight body height after standing up, mm
         */
        Driver(const int (*servoIds)[3], const LegMath::Calibration* calibrations, const int* firmwareLeg,
               float restHeight, float standHeight)
            : servoIds(servoIds), calibrations(calibrations), firmwareLeg(firmwareLeg), standHeight(standHeight),
              kinematics(Gait::RobotGeometry::COXA_LENGTH, Gait::RobotGeometry::FEMUR_LENGTH, Gait::RobotGeometry::TIBIA_LENGTH),
              planner(kinematics, Gait::RobotGeometry::LEGS, limits, LEG_COUNT){
            planner.getConfig().restHeight = restHeight;
        }

        /** Start (again): servo limits from the calibration, rest pose. @return false if impossible */
        bool begin(uint32_t nowMs){
            updateLimits();
            startMs = nowMs;
            started = planner.resetResting();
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
        /** @param fresh the command is recent - only then do its ON/OFF change the posture */
        int tick(const Control::Command& command, bool fresh, float dt, uint32_t nowMs, int* ids, float* angles){
            if(!started){
                return 0;
            }
            posedLegs = (int)((nowMs - startMs) / START_STAGGER_MS) + 1;
            if(posedLegs >= LEG_COUNT){
                posedLegs = LEG_COUNT;
                if(fresh){
                    if(stepHeight(command) > 0){
                        planner.getConfig().stepHeight = stepHeight(command);
                    }
                    // 4 LEGS before ON/OFF: lying down from the four legs mode leaves it (puts the legs down first)
                    planner.setQuadruped(command.quadruped);
                    if(command.active){
                        planner.standUp(standHeight);
                    }else{
                        planner.lieDown();
                    }
                }
                Velocity v = fromCommand(command);
                // DANCE on four legs: on the spot, the right stick always tilts (Dance; the simulator's FreeGait alike)
                bool dance = command.dance && planner.isQuadruped();
                if(command.tilt || dance){
                    // stick mode TILT: the right stick's deflection is the body's tilt (no crab, no height),
                    // the left stick walks and turns as always (user 2026-10-20: walking tilted)
                    Tilt t = tiltFromCommand(command);
                    planner.setBodyTilt(t.roll, t.pitch);
                    v.vx = 0;
                    v.vz = 0;
                    v.vy = dance ? 0 : axis(command.leftY) * speedLimit(command);
                    if(dance){
                        v.yawRate = 0;
                    }
                }else{
                    planner.setBodyTilt(0, 0);
                }
                if(dance){
                    danceMoves.tick(planner, Gait::RobotGeometry::LEGS, dt,
                                    command.tempo > 0 ? (float)command.tempo : DEFAULT_TEMPO,
                                    planner.getPose().roll / planner.getConfig().maxTilt);
                    dancing = true;
                }else if(dancing){
                    Gait::Dance::stop(planner);
                    danceMoves.restart();
                    dancing = false;
                }
                planner.tick(dt, v.vx, v.vy, v.vz, v.yawRate);
                if(++ticksSinceMaxStep >= MAX_STEP_HEIGHT_PERIOD && planner.getPosture() == Gait::GaitPlanner::STANDING){
                    ticksSinceMaxStep = 0;
                    float highest = planner.maxStepHeight();
                    maxStepHeight = highest < MAX_STEP_HEIGHT ? highest : MAX_STEP_HEIGHT;
                }
            }
            invalidLegs = 0;
            int count = 0;
            for(int i = 0; i < posedLegs; i++){
                ServoAngles servo;
                if(!servoAngles(i, servo, joints[i])){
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
            Gait::JointAngles joint;
            return servoAngles(i, out, joint);
        }

        /** Same, the geometric joint angles too */
        bool servoAngles(int i, ServoAngles& out, Gait::JointAngles& joint){
            const float* foot = planner.getFootInLegFrame(i);
            if(!kinematics.inverse(foot[0], foot[1], foot[2], joint)){
                return false;
            }
            return jointsToServos(joint, i, calibrations, firmwareLeg, out);
        }

        const Gait::GaitPlanner& getPlanner() const { return planner; }
        /** Dancing on four legs (the remote's DANCE) */
        bool isDancing() const { return dancing; }
        bool isStarted() const { return started; }
        /** All legs in the start pose, the planner follows the commands */
        bool isRunning() const { return started && posedLegs >= LEG_COUNT; }
        /**
         * Highest foot lift for the remote's slider, mm: what the servos allow at the neutral points at the
         * current height (updated while standing), at most MAX_STEP_HEIGHT
         */
        float getMaxStepHeight() const { return maxStepHeight; }
        /** Bit i set = planner leg i was not driven in the last tick */
        int getInvalidLegs() const { return invalidLegs; }

        /** Geometric joint angles of planner leg i in the last tick */
        const Gait::JointAngles& getJoints(int i) const { return joints[i]; }
        const Gait::LegKinematics& getKinematics() const { return kinematics; }

        /** What the last tick commanded, for the simulator */
        void fillTelemetry(Control::TelemetrySample& sample, uint32_t nowMs) const{
            sample.ms = nowMs;
            sample.swinging = 0;
            sample.driven = 0;
            for(int i = 0; i < LEG_COUNT; i++){
                // in the air: stepping or raised (four legs mode)
                if(planner.getPhase(i) != Gait::GaitPlanner::STANCE){
                    sample.swinging |= 1 << i;
                }
                if(started && i < posedLegs && !(invalidLegs & (1 << i))){
                    sample.driven |= 1 << i;
                }
                sample.joints[i * 3] = joints[i].coxa;
                sample.joints[i * 3 + 1] = joints[i].femur;
                sample.joints[i * 3 + 2] = joints[i].tibia;
            }
            const Gait::BodyPose& pose = planner.getPose();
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
        float standHeight;
        Gait::LegKinematics kinematics;
        Gait::JointLimits limits[LEG_COUNT];
        Gait::GaitPlanner planner;
        /** DANCE: the moves, and whether they ran in the last tick */
        Gait::Dance danceMoves;
        bool dancing = false;
        bool started = false;
        uint32_t startMs = 0;
        int posedLegs = 0;
        int ticksSinceMaxStep = 0;
        float maxStepHeight = MAX_STEP_HEIGHT;
        int invalidLegs = 0;
        /** Geometric joint angles of the last commands (planner legs) */
        Gait::JointAngles joints[LEG_COUNT] = {};
    };
}

#endif
