#ifndef GAIT_PLANNER_H2S_H
#define GAIT_PLANNER_H2S_H

#include "robotGeometry.h"
#include "legKinematics.h"
#include "supportPolygon.h"
#include "legClearance.h"
#include "tilt.h"
#include "reach.h"
#include "gaitConfig.h"
#include "gaitTypes.h"
#include "governor.h"
#include "neutralPoints.h"
#include "raisedLegs.h"
#include "stability.h"
#include "swingLegs.h"
#include "liftScheduler.h"
#include "crawl.h"
#include "settler.h"
#include "postureMachine.h"

namespace Gait {

    /**
     * Free gait planner - port of pl.siarko.robot.gait.GaitPlanner (keep both in sync; the native test
     * test_gait replays traces recorded from the Java one).
     *
     * The robot walks by moving its body - feet on the ground (stance) stay fixed in the world frame,
     * so in each leg's frame they move opposite to the body. Every tick:
     *  1. the body moves as far as the command asks, but never so far that a stance foot would leave
     *     its reachable area - it slows down instead (speed scale below 1)
     *  2. legs in the air (swing) continue towards their new foothold and land
     *  3. stance legs that will soon run out of reach are lifted - the most urgent first - if no
     *     neighbour is in the air and the remaining feet keep the centre of mass inside the support
     *     polygon with a safety margin
     * Gait patterns (tripod, wave...) are not programmed, they emerge from these rules.
     * Swing legs move in the body frame, so body motion never pushes them out of reach.
     *
     * Units: mm, mm/s, radians, rad/s, seconds. No allocations.
     */
    class GaitPlanner : public GaitTypes{
    public:
        static const int MAX_LEGS = RobotGeometry::LEG_COUNT;

        /**
         * @param legs   mounts, numbered around the body (neighbours are i-1 and i+1)
         * @param limits servo travel of each leg - the planner never plans a pose outside it
         */
        GaitPlanner(const LegKinematics& kinematics, const LegMount* legs, const JointLimits* limits, int legCount);

        /**
         * Stand at the world origin: body at the given height, every foot at its neutral point.
         * @return false if no foot position is reachable at that height (state unchanged then)
         */
        bool reset(float bodyHeight);

        /** Lie on the floor in the rest pose, as if lying down had just finished. @return false if impossible */
        bool resetResting();
        /** Get up from RESTING (or stop lying down) to the given body height, mm (restHeight..maxBodyHeight; NaN: ignored) */
        void standUp(float bodyHeight);
        /**
         * Stop and lie down on the floor (from STANDING or while standing up). In the quadruped mode (or on the
         * way into / out of it) the raised legs are put down first, the mode is left.
         */
        void lieDown();
        Posture getPosture() const { return postures.posture; }

        /**
         * Walk on four legs (true): standing, the four legs left step to their quadruped neutral points, then
         * the front legs go up one after the other and stay there - or back on six (false): the front legs
         * down one after the other, then every foot to the six legs neutral points. Asked while lying or
         * standing up: it happens once standing. A transition always finishes; the other one follows.
         */
        void setQuadruped(bool on);
        /** In the quadruped mode: the front legs held up (STANDING) */
        bool isQuadruped() const { return postures.quad; }
        bool isQuadrupedWanted() const { return postures.quadWanted; }
        /**
         * Standing on four legs, no transition: the dance hooks act (setRaisedOffset, setHeightBob) - isQuadruped()
         * stays true while the legs go down
         */
        bool canDance() const { return postures.quad && postures.posture == STANDING; }
        /**
         * On four legs: the leg the crawl lifts next (-1: none, not on four legs) - its support triangle is
         * the other three feet (a leg in the air: where it lands)
         */
        int getCrawlNext() const;

        /**
         * Advance the simulation.
         * @param dt      seconds since the last tick
         * @param vx      body velocity along body X, mm/s
         * @param vy      body velocity along body Y, mm/s
         * @param vz      body height change, mm/s
         * @param yawRate body rotation speed, rad/s (counter-clockwise seen from above)
         */
        void tick(float dt, float vx, float vy, float vz, float yawRate);

        const BodyPose& getPose() const { return pose; }
        int getLegCount() const { return legCount; }
        Phase getPhase(int i) const { return phase[i]; }
        /** Foot position of stance leg i in the world frame */
        const float* getFootWorld(int i) const { return footWorld[i]; }
        /** Foot position of leg i in the level body frame (z + pose.z = height above the floor) */
        const float* getFootInBodyFrame(int i) const { return footBody[i]; }
        /** Foot position of leg i in its own frame (input for IK) */
        const float* getFootInLegFrame(int i) const { return footLeg[i]; }
        /** Leg i's neutral point (level body frame) as last computed - for the parity trace */
        const float* getNeutralPoint(int i) const { return neutral.get(i); }
        /** The body velocity the planner follows (the command after the governor and the acceleration limits): mm/s along
         * body X / Y, rad/s counter-clockwise; the height rate, mm/s */
        float getCommandVx() const { return commandVx; }
        float getCommandVy() const { return commandVy; }
        float getCommandYawRate() const { return commandYawRate; }
        float getHeightSpeed() const { return heightSpeed; }
        /** 1 = moving at the commanded speed, 0 = blocked by a leg's range of motion */
        float getSpeedScale() const { return speedScale; }
        /** The speed governor's share of the command in the last tick (1 = not limited) */
        float getGovernorScale() const { return governorScale; }
        /** Distance of the centre of mass from the edge of the support polygon, mm (negative = falling) */
        float getStabilityMargin() const { return stabilityMargin; }
        /** No reachable neutral foot point at the current height - the neutral points were not updated */
        bool hasNeutralError() const { return neutral.hasError(); }
        /** The stability margin in force, mm: on four legs quadStabilityMargin, else minStabilityMargin */
        float getMinStabilityMargin() const { return stability.required(); }

        /**
         * Dance: turn the joints of raised leg i from the raised pose (rad: coxa counter-clockwise, femur down, tibia
         * bent more) - followed at raisedOffsetSpeed, within the servo travel, only while standing on four legs
         */
        void setRaisedOffset(int i, float coxa, float femur, float tibia){
            raised.setOffset(i, coxa, femur, tibia);
        }
        /** Dance: the body this far above (+) / below its height, mm - followed standing still, as far as reachable */
        void setHeightBob(float dz){ heightBobWanted = dz; }
        float getHeightBob() const { return heightBob; }

        /**
         * Highest foot lift the servos allow at every leg's neutral point at the current height, mm (at most
         * MAX_STEP_SEARCH) - higher steps are cut there anyway. For a remote's slider.
         */
        float maxStepHeight();
        /**
         * Body tilt to reach while standing (rad; roll and pitch together at most maxTilt, 20 deg) - see BodyPose
         * for the directions. It has priority over walking; lying down / standing up level the body first.
         */
        GaitPlanner& setBodyTilt(float roll, float pitch);
        /**
         * The floor's slope relative to gravity (rad, as BodyPose: roll > 0 = the right side down, pitch > 0 = the front
         * up; from the IMU - GaitDriver). The stability checks then take the centre of mass where gravity puts it on the
         * floor: the body origin moved downhill by its height x tan(slope) - 14 mm at 80 mm on a 10 deg slope. 0, 0 (the
         * default) = a level floor.
         */
        GaitPlanner& setFloorSlope(float roll, float pitch);
        /** @param value stance time at least this many swings (0 = no governor) */
        GaitPlanner& setGovernorK(float value){ config.governorK = value; governor.restart(); return *this; }
        /** The tuning - see GaitConfig */
        GaitConfig& getConfig(){ return config; }
        const GaitConfig& getConfig() const { return config; }

    private:
        GaitConfig config;
        Governor governor;
        friend class Governor;
        static constexpr float EPSILON = 1e-4f;
        /** Iterations of every bisection search - 2^-12 of the searched range */
        static const int SEARCH_ITERATIONS = 12;
        /** At least this many feet stay on the ground (a lift leaves the rest a support polygon) */
        static const int MIN_STANCE_LEGS = 3;
        /** Speed scale below this: the body is blocked, waiting for the legs */
        static constexpr float BLOCKED_SCALE = 0.05f;
        /** The neutral points and the governor's limit are found again when the tilt changes by this, rad */
        static constexpr float SAME_TILT = (float)(1 * M_PI / 180);

        const LegKinematics& kinematics;
        const LegMount* legs;
        const JointLimits* limits;
        int legCount;

        // --- state ---
        BodyPose pose;
        Phase phase[MAX_LEGS];
        float footWorld[MAX_LEGS][3];
        float footBody[MAX_LEGS][3];
        float footLeg[MAX_LEGS][3];
        /** The legs in the air (SWING) */
        SwingLegs swingLegs;
        friend class SwingLegs;
        /** Each leg's swing (SwingLegs::swings) */
        SwingLegs::Swing (&swings)[MAX_LEGS] = swingLegs.swings;
        /** Joint angles of each leg's current foot position (coxa, femur, tibia) - the joint speed limit */
        float jointNow[MAX_LEGS][3];
        /** Legs the quadruped mode raises: the front pair (the largest mount y) */
        int raiseMask;
        /** The legs' neutral points */
        NeutralPoints neutral;
        friend class NeutralPoints;
        /** Postures and their transitions, the mode flags */
        PostureMachine postures;
        friend class PostureMachine;
        /** How far shiftBody moved the body since the last motion command (level body frame), mm - see settleShifting */
        float bodyShiftX = 0, bodyShiftY = 0;
        /** The legs out of the gait (RAISED) */
        RaisedLegs raised;
        friend class RaisedLegs;
        /** Support polygon, stability margins */
        Stability stability;
        friend class Stability;
        /** Stepping on six legs / on four */
        LiftScheduler lifts;
        friend class LiftScheduler;
        Crawl crawl;
        friend class Crawl;
        /** Feet back to their neutral points when idle */
        Settler settler;
        friend class Settler;
        /** Dance (setHeightBob): the body height moved from its base (mm), wanted and now (rate limited) */
        float heightBobWanted = 0, heightBob = 0;

        float commandVx = 0, commandVy = 0, commandYawRate = 0;
        /** How long no motion has been commanded, s */
        float idleTime = 0;
        float lastDt = 0;
        /** Body height speed, mm/s, limited in acceleration */
        float heightSpeed = 0;
        /** This tick's height change was cut short by a leg's reach (moveHeight) - for the PostureMachine (update) */
        bool heightLimited = false;
        float speedScale = 1;
        /** The speed governor's share of the command in the last tick */
        float governorScale = 1;
        /** Body tilt wanted (setBodyTilt), rad */
        float tiltRoll = 0, tiltPitch = 0;
        /**
         * The floor's slope relative to gravity (setFloorSlope): the centre of mass's shift along the floor per mm of
         * body height, level frame (x right, y forward) - 0 = a level floor
         */
        float slopeX = 0, slopeY = 0;
        /** On four legs: the centre of mass's offset from the body origin (level body frame, mm) - updateComOffset */
        float comOffsetX = 0, comOffsetY = 0;
        float comScratch[3];
        /** The body's tilt (pose.roll / pitch) and a candidate pose's (isFeasible) - the tilt every Reach query takes */
        Tilt poseTilt, candidateTilt;
        Tilt levelTilt;
        /**
         * Levelling is blocked by this stance leg (-1 = not blocked): the feet stepped while the body was tilted
         * and this one would leave its reach - it steps to its neutral point (walking: as the most urgent leg)
         */
        int tiltBlockingLeg = -1;
        /** feasibility: no reason against the pose / one that is not a single stance leg (clearance, stability) */
        static const int FEASIBLE = -1, INFEASIBLE = -2;
        float stabilityMargin = 0;

        // --- scratch ---
        BodyPose candidate;
        float point[3];
        float point2[3];
        /** isFeasible: a centre of mass (centreOfMass) */
        float com[2];
        LegClearance clearance;
        /** Where the feet can go */
        Reach reach;
        /** The joint angles of the last reach check (Reach::angles - the same object) and other IK / FK scratch */
        JointAngles& angles = reach.angles;
        float candidateFoot[MAX_LEGS][3];
        JointAngles startAngles;
        JointAngles targetAngles;
        JointAngles fromAngles;
        JointAngles toAngles;
        float desired[3];
        float nextSwing[3];
        float footI[3];
        float footNeighbour[3];
        float segmentEndI[2];
        float bodyI[3];
        /** isFeasible: each leg's top view segment end with the body at the candidate pose */
        float candidateEnd[MAX_LEGS][2];

        bool isMovingCommanded() const;
        void accelerate(float dt, float vx, float vy, float yawRate);
        static float approach(float value, float target, float step);

        void moveBody(float dt);
        /** @return the change was cut short: the full one is not feasible (a leg's reach) */
        bool moveHeight(float dz);
        const BodyPose& stepPose(float dt, float scale);
        bool isFeasible(const BodyPose& candidatePose, const SupportPolygon& support);
        /** The centre of mass of a body at `p` projected along gravity onto the floor (setFloorSlope), world frame - into out */
        void centreOfMass(const BodyPose& p, float* out) const;
        /** With legs raised: the nominal four legs stance's centre of mass (NeutralPoints::centreQuadruped) - see GaitPlanner.java */
        void updateComOffset();
        /**
         * isFeasible, except that stance leg `lifted` (about to be lifted: the crawl's shift for its step) may go
         * beyond its comfort radius - its reach still counts
         */
        bool isFeasibleLifting(const BodyPose& candidatePose, const SupportPolygon& support, int lifted);
        /** isFeasible with the reason: FEASIBLE, the stance leg that makes it infeasible (out of its reach...) or INFEASIBLE (something else - clearance, stability) */
        int feasibility(const BodyPose& candidatePose, const SupportPolygon& support, int lifted);
        /** feasibility, candidateTilt set */
        int feasibilityTilted(const BodyPose& candidatePose, const SupportPolygon& support, int lifted);
        bool isFootAllowed(int i, float x, float y, float z);
        bool isClearOf(int i, float x, float y, float z, int j, const float* footJ);
        /** The neighbours of leg i: the next legs either way that are not RAISED (i + 1, i - 1 on six legs) */
        int nextLeg(int i) const;
        int previousLeg(int i) const;
        int neighbour(int i, int k) const { return k > 0 ? nextLeg(i) : previousLeg(i); }
        /** @return moveHeight's: cut short */
        bool moveHeightBob(float dt);
        bool hasRaisedLegs() const;
        void shiftBodyTowardsSupportWithout(int lifted, float dt);
        static int frontLegs(const LegMount* legs, int legCount);
        bool shiftBody(float dx, float dy, float dt);
        float neutralOffset(int i);
        /** @param predict also keep clear of where the neighbours will be when the foot lands */
        float timeToLimit(int i);
        /** timeToLimit, except the leg that blocks levelling (tiltBlockingLeg): 0 - it is due at once */
        float urgency(int i){ return i == tiltBlockingLeg ? 0 : timeToLimit(i); }
        bool isLegFeasibleAt(int i, const BodyPose& at);
        void footAt(int i, const BodyPose& at, float* out);
        float footVelocityX(float x, float y) const;
        float footVelocityY(float x, float y) const;
        float reachAlongRay(int i, float x, float y, float z, float dx, float dy);
        float reachAlongRay(int i, float x, float y, float z, float dx, float dy, bool neighbours);
        bool isFootAllowedBy(int i, float x, float y, float z, bool neighbours);
        void tilt(float dt, float roll, float pitch);
        float walkingTilt(float angle);
        bool isTiltFeasible(float roll, float pitch, const SupportPolygon& support);
        /** feasibility of the body tilted to (roll, pitch) */
        int tiltFeasibility(float roll, float pitch, const SupportPolygon& support);
        void neutralPoint(int i, float* out);
        void updateFeet();
    };
}

#endif
