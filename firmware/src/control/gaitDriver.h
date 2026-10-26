#ifndef GAIT_DRIVER_H2S_H
#define GAIT_DRIVER_H2S_H

#include <stdint.h>
#include "command.h"
#include "telemetry.h"
#include "../gait/gaitPlanner.h"
#include "../gait/servoLimits.h"
#include "../gait/dance.h"
#include "../gait/stickCommand.h"
#include "bodyLevel.h"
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

    /** Foot lift the remote can set, mm (the planner lowers it where the servos don't allow it) */
    const float MIN_STEP_HEIGHT = 10.0f;
    const float MAX_STEP_HEIGHT = 40.0f;
    /** DANCE tempo when the remote sends none, beats per minute */
    const float DEFAULT_TEMPO = 120.0f;
    /** How often the highest possible lift is recomputed, ticks (~80 IK calls) */
    const int MAX_STEP_HEIGHT_PERIOD = 10;
    const int LEG_COUNT = Gait::RobotGeometry::LEG_COUNT;
    const int MAX_COMMANDS = LEG_COUNT * 3;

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

    /** Leg i's three servo commands appended to the channel / angle pairs (ids, angles) at count */
    inline void appendCommands(const ServoAngles& servo, int i, const int (*servoIds)[3], const int* firmwareLeg,
                               int* ids, float* angles, int& count){
        const float command3[3] = {servo.coxa, servo.femur, servo.tibia};
        for(int j = 0; j < 3; j++){
            ids[count] = servoIds[firmwareLeg[i]][j];
            angles[count] = command3[j];
            count++;
        }
    }

    /** Telemetry: the joint angles of the legs (planner order) and the body pose */
    inline void fillJointsAndPose(Control::TelemetrySample& sample, const Gait::JointAngles* joints,
                                  const Gait::BodyPose& pose){
        for(int i = 0; i < LEG_COUNT; i++){
            sample.joints[i * 3] = joints[i].coxa;
            sample.joints[i * 3 + 1] = joints[i].femur;
            sample.joints[i * 3 + 2] = joints[i].tibia;
        }
        sample.pose[0] = pose.x;
        sample.pose[1] = pose.y;
        sample.pose[2] = pose.z;
        sample.pose[3] = pose.yaw;
        sample.pose[4] = pose.roll;
        sample.pose[5] = pose.pitch;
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

        /**
         * Start (again): servo limits from the calibration, rest pose - all legs go there on the first tick (user
         * 2026-10-24: the old one-leg-every-300-ms start never worked, B27, and was not missed). @return false if impossible
         */
        bool begin(){
            updateLimits();
            posed = false;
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
            // the first tick only poses the legs (the gait's joint angles exist from then on); the planner runs after it
            if(posed){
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
                // the sticks -> velocity and tilt (Gait::StickCommand, the simulator's FreeGait alike): stick mode TILT
                // tilts with the right stick and walks with the left (user 2026-10-20: walking tilted); DANCE on four
                // legs: on the spot, the right stick tilts
                bool dance = command.dance && planner.canDance();
                const Gait::StickCommand& v = sticks.set(command.leftX, command.leftY, command.rightX, command.rightY,
                                                         command.maxSpeed, command.tilt, dance);
                // LEVEL (only a fresh command changes it - a short gap keeps the body as it is): the tilt relative to
                // gravity, the IMU closes the loop (docs/levelling-plan.md); not while dancing
                if(fresh){
                    levelOn = command.level;
                }
                Control::BodyLevel::Input in;
                in.on = levelOn && !dance;
                // on four legs a leg in the air tips the body towards its corner - not the floor (00072)
                in.hold = false;
                if(planner.isQuadruped()){
                    for(int i = 0; i < LEG_COUNT; i++){
                        in.hold |= planner.getPhase(i) == Gait::GaitPlanner::SWING;
                    }
                }
                Gait::GaitPlanner::Posture posture = planner.getPosture();
                in.standing = posture == Gait::GaitPlanner::STANDING;
                in.lying = posture == Gait::GaitPlanner::RESTING || posture == Gait::GaitPlanner::LYING_DOWN;
                in.wantRoll = v.roll;
                in.wantPitch = v.pitch;
                in.imuUsable = imuUsable;
                in.measuredRoll = imuRoll;
                in.measuredPitch = imuPitch;
                in.poseRoll = planner.getPose().roll;
                in.posePitch = planner.getPose().pitch;
                in.maxTilt = planner.getConfig().maxTilt;
                in.dt = dt;
                float tiltRoll, tiltPitch;
                level.update(in, tiltRoll, tiltPitch);
                planner.setBodyTilt(tiltRoll, tiltPitch);
                // stage 2: the stability checks take the centre of mass where gravity puts it on that floor
                planner.setFloorSlope(level.slopeRoll, level.slopePitch);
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
            posed = true;
            invalidLegs = 0;
            int count = 0;
            for(int i = 0; i < LEG_COUNT; i++){
                ServoAngles servo;
                if(!servoAngles(i, servo, joints[i])){
                    // never expected - the planner stays within the limits; the leg holds its position
                    invalidLegs |= 1 << i;
                    continue;
                }
                appendCommands(servo, i, servoIds, firmwareLeg, ids, angles, count);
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

        /**
         * The IMU's body tilt relative to gravity for the levelling (rad, as BodyPose), before each tick;
         * usable = a reading upright enough for roll / pitch
         */
        void setImu(bool usable, float roll, float pitch){
            imuUsable = usable;
            imuRoll = roll;
            imuPitch = pitch;
        }

        /** LEVEL is on (the last fresh command's) and the levelling's state */
        bool isLevelOn() const { return levelOn; }
        const Control::BodyLevel& getLevel() const { return level; }

        const Gait::GaitPlanner& getPlanner() const { return planner; }
        /** Dancing on four legs (the remote's DANCE) */
        bool isDancing() const { return dancing; }
        bool isStarted() const { return started; }
        /** The legs were posed (a tick ran), the planner follows the commands */
        bool isRunning() const { return started && posed; }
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
                if(started && posed && !(invalidLegs & (1 << i))){
                    sample.driven |= 1 << i;
                }
            }
            fillJointsAndPose(sample, joints, planner.getPose());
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
        Gait::StickCommand sticks;
        bool dancing = false;
        /** The levelling (docs/levelling-plan.md): on / off from the last fresh command; the IMU's last reading */
        Control::BodyLevel level;
        bool levelOn = false;
        bool imuUsable = false;
        float imuRoll = 0, imuPitch = 0;
        bool started = false;
        /** The first tick after begin() commanded the start pose */
        bool posed = false;
        int ticksSinceMaxStep = 0;
        float maxStepHeight = MAX_STEP_HEIGHT;
        int invalidLegs = 0;
        /** Geometric joint angles of the last commands (planner legs) */
        Gait::JointAngles joints[LEG_COUNT] = {};
    };
}

#endif
