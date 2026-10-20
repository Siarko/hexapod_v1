#ifndef GAIT_PLANNER_H2S_H
#define GAIT_PLANNER_H2S_H

#include "robotGeometry.h"
#include "legKinematics.h"
#include "supportPolygon.h"
#include "legClearance.h"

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
    class GaitPlanner{
    public:
        enum Phase { STANCE, SWING };

        /**
         * RESTING: lying on the floor, legs straight out sideways (parallel), feet just above the floor -
         * the belly takes the weight. STANDING: walking; motion commands are ignored otherwise.
         * Transitions go in stages (~10 mm, 2-4): every foot steps to a foothold reachable over the whole
         * next stage (at most 115 mm out - less torque), then the body moves to the stage height on the
         * planted feet; loaded legs keep the walking coxa direction, the sideways rest points are reached
         * in the air while the belly carries the body. The feet never slide. See GaitPlanner.java.
         */
        enum Posture { RESTING, STANDING_UP, STANDING, LYING_DOWN };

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
        /** Get up from RESTING (or stop lying down) to the given body height, mm */
        void standUp(float bodyHeight);
        /** Stop and lie down on the floor (from STANDING or while standing up) */
        void lieDown();
        Posture getPosture() const { return posture; }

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
        /** 1 = moving at the commanded speed, 0 = blocked by a leg's range of motion */
        float getSpeedScale() const { return speedScale; }
        /** The speed governor's share of the command in the last tick (1 = not limited) */
        float getGovernorScale() const { return governorScale; }
        /** Distance of the centre of mass from the edge of the support polygon, mm (negative = falling) */
        float getStabilityMargin() const { return stabilityMargin; }
        /** No reachable neutral foot point at the current height - the neutral points were not updated */
        bool hasNeutralError() const { return neutralError; }

        GaitPlanner& setSwingDuration(float value){ swingDuration = value; return *this; }
        GaitPlanner& setStepHeight(float value){ stepHeight = value; return *this; }
        float getStepHeight() const { return stepHeight; }
        /**
         * Highest foot lift the servos allow at every leg's neutral point at the current height, mm (at most
         * 60) - higher steps are cut there anyway. For a remote's slider.
         */
        float maxStepHeight();
        GaitPlanner& setLiftAheadTime(float value){ liftAheadTime = value; return *this; }
        GaitPlanner& setFootholdFraction(float value){ footholdFraction = value; return *this; }
        GaitPlanner& setMinStabilityMargin(float value){ minStabilityMargin = value; return *this; }
        GaitPlanner& setMinFootRadius(float value){ minFootRadius = value; return *this; }
        /** @param value rad, 0 = only the geometric limit */
        GaitPlanner& setMinStanceKnee(float value){ minStanceKnee = value; return *this; }
        /** @param value mm, 0 = no stroke centring */
        GaitPlanner& setMaxCenteredStepOffset(float value){ maxCenteredStepOffset = value; return *this; }
        /**
         * Body tilt to reach while standing (rad; roll and pitch together at most maxTilt, 20 deg) - see BodyPose
         * for the directions. It has priority over walking; lying down / standing up level the body first.
         */
        void setBodyTilt(float roll, float pitch);
        float getMaxTilt() const { return maxTilt; }
        /** @param value stance time at least this many swings (0 = no governor) */
        GaitPlanner& setGovernorK(float value){ governorK = value; governorCachedLimit = NAN; governorLeg = -1; return *this; }
        GaitPlanner& setMaxBodyHeight(float value){ maxBodyHeight = value; return *this; }
        /** @param value rad/s, 0 = no limit */
        GaitPlanner& setMaxJointSpeed(float value){ maxJointSpeed = value; return *this; }
        float getMaxBodyHeight() const { return maxBodyHeight; }
        GaitPlanner& setMaxAcceleration(float value){ maxAcceleration = value; return *this; }
        /** Body (coxa plane) height when lying on the belly, mm */
        GaitPlanner& setRestHeight(float value){ restHeight = value; return *this; }
        float getRestHeight() const { return restHeight; }

    private:
        // --- tuning --- (see GaitPlanner.java for the reasoning behind each value)
        float swingDuration = 0.3f;
        float stepHeight = 15.0f;
        float minStabilityMargin = 10.0f;
        float liftAheadTime = 0.8f;
        float footholdFraction = 0.8f;
        float maxStepOffset = 35.0f;
        /** Stroke centring: a foothold as far ahead as the foot was behind at lift-off, at most this, mm (0 = off) */
        float maxCenteredStepOffset = 55.0f;
        /**
         * Speed governor: a stance lasts at least this many swings (0 = off) - see governor(). Sweep 2026-10-19
         * (20-120 mm): 2.0 = no stuck case, braking at 160 mm/s 19 % -> 4 %; 1.6: 1 stuck; 1.0-1.3: 20-32
         */
        float governorK = 2.0f;
        /** Largest body tilt (roll and pitch together), rad - user 2026-10-19: 20 deg to start with */
        float maxTilt = (float)(20 * M_PI / 180);
        /** A stance knee stays bent at least this much, rad (the body waits; "not further"), 0 = off */
        float minStanceKnee = (float)(8 * M_PI / 180);
        float comfortRadius = 60.0f;
        float legClearance = 25.0f;
        /** Feet stay this far from the coxa axis (high up the servos could put them under it), mm */
        float minFootRadius = RobotGeometry::COXA_LENGTH + 20;
        /** Highest body height when walking, mm - above it there is almost no reach left for stepping */
        float maxBodyHeight = 120.0f;
        /**
         * Fastest a joint may turn, rad/s (0 = no limit) - 300 deg/s, the servos do 460 without load. Swings
         * take as long as their joint moves need (at least swingDuration), the body slows down for its stance
         * legs. Off by default (stalls on the robot at 300 deg/s, 2026-10-19) - see GaitPlanner.java.
         */
        float maxJointSpeed = 0;
        /** Idle this long -> feet step back to their neutral points, s */
        float settleDelay = 1.0f;
        /** Closer than this a settling step would be a barely visible shuffle, mm */
        float settleTolerance = 6.0f;
        /** Same while the body goes up or down (the neutral points move with the height) */
        float movingSettleTolerance = 8.0f;
        float settleSwingDuration = 0.5f;
        float settleStepHeight = 10.0f;
        /** Acceleration limits: mm/s^2, rad/s^2, mm/s^2 (height) */
        float maxAcceleration = 200.0f;
        float maxYawAcceleration = 2.0f;
        float maxHeightAcceleration = 40.0f;
        /** Body height speed when lying down / standing up, mm/s */
        float postureHeightSpeed = 15.0f;
        float restHeight = 20.0f;
        /** At rest the feet are this far above the floor, mm */
        float restFootLift = 2.0f;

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
        float swingStart[MAX_LEGS][3];
        float swingTarget[MAX_LEGS][3];
        float swingProgress[MAX_LEGS];
        float swingLift[MAX_LEGS];
        /** Duration of the current swing of each leg, s */
        float swingTime[MAX_LEGS];
        /** The shortest the current swing was allowed to take (for a replan) */
        float swingMinTime[MAX_LEGS];
        /** Duration of each leg's last walking swing, s (0 = none yet) */
        float walkSwingTime[MAX_LEGS];
        /** How far behind its neutral point (along the foot's motion) each leg was last lifted, mm */
        float liftBehind[MAX_LEGS];
        /** The swing puts the foot straight down where it was held (putDown) */
        bool swingDown[MAX_LEGS];
        /** Joint angles of each leg's current foot position (coxa, femur, tibia) - the joint speed limit */
        float jointNow[MAX_LEGS][3];
        float neutral[MAX_LEGS][3];
        float neutralHeight = NAN;
        float neutralRoll = NAN, neutralPitch = NAN;
        bool neutralError = false;
        int swingHeldTicks[MAX_LEGS];
        /** reachRange: middle of the last range found for each leg, in samples (-1 = none) - only a starting point */
        int reachHint[MAX_LEGS];

        float commandVx = 0, commandVy = 0, commandYawRate = 0;
        /** How long no motion has been commanded, s */
        float idleTime = 0;
        /** Body height speed, mm/s, limited in acceleration */
        float heightSpeed = 0;
        /** The last height change was cut short by a leg's reach */
        bool heightLimited = false;
        Posture posture = STANDING;
        int postureStep = 0;
        /** Time spent in the current posture step, s */
        float postureStepTime = 0;
        float lastDt = 0;
        float standHeight = 0;
        /**
         * Neutral points: for this body height (NaN = the current one), coxa direction blend (0 = straight
         * out sideways, 1 = coxa centre) and position along the reach (0.5 = middle)
         */
        float neutralSpecHeight = NAN;
        float neutralBlend = 1;
        /** Loaded transition stage: the foothold for a stage from neutralSpecFrom to neutralSpecHeight */
        bool neutralTransition = false;
        float neutralSpecFrom = NAN;
        float neutralCachedSpec = NAN;
        float neutralCachedBlend = 1;
        bool neutralCachedTransition = false;
        float neutralCachedFrom = NAN;
        /** Posture transition stages */
        int stage = 0, stageCount = 1;
        float stageStartHeight = 0, stageEndHeight = 0;
        float speedScale = 1;
        /** Governor: its share of the command, the cached limit (NAN = none) and what it was found for */
        float governorScale = 1;
        /** Body tilt wanted (setBodyTilt), rad, and how fast it tilts, rad/s */
        float tiltRoll = 0, tiltPitch = 0;
        static constexpr float TILT_RATE = (float)(45 * M_PI / 180);
        /** Bisection steps of a tilt step blocked by the reach: 1/64 of a step is enough (12 made slow ticks on the ESP32) */
        static const int TILT_SEARCH_ITERATIONS = 6;
        /** The neutral points and the governor's limit are found again when the tilt changes by this, rad */
        static constexpr float SAME_TILT = (float)(1 * M_PI / 180);
        /** A leg that blocks levelling steps only if its neutral point is at least this far, mm */
        static constexpr float SETTLE_MIN_OFFSET = 2;
        /**
         * A body tilt for the level frame <-> body frame step: cosines and sines of roll and pitch, found again
         * only when the angles change (the reach checks use them hundreds of times per tick)
         */
        struct Tilt{
            float roll = 0, pitch = 0;
            bool level = true;
            float cr = 1, sr = 0, cp = 1, sp = 0;

            void set(float r, float p){
                if(r == roll && p == pitch){
                    return;
                }
                roll = r;
                pitch = p;
                level = r == 0 && p == 0;
                cr = (float)GaitMath::cos(r);
                sr = (float)GaitMath::sin(r);
                cp = (float)GaitMath::cos(p);
                sp = (float)GaitMath::sin(p);
            }
        };
        /**
         * The body's tilt (pose.roll / pitch) and a candidate pose's; the reach checks use reachTilt - the
         * candidate's inside isFeasible, the pose's everywhere else (copies: a few floats)
         */
        Tilt poseTilt, candidateTilt, reachTilt;
        Tilt levelTilt;
        /**
         * Levelling is blocked by this stance leg (-1 = not blocked): the feet stepped while the body was tilted
         * and this one would leave its reach - it steps to its neutral point (walking: as the most urgent leg)
         */
        int tiltBlockingLeg = -1;
        /** The stance leg that made the last isFeasible false (-1: something else - clearance, stability) */
        int infeasibleLeg = -1;
        float governorCachedLimit = NAN;
        float governorDir[3] = {0, 0, 0};
        float governorHeight = 0;
        float governorRoll = 0, governorPitch = 0;
        float governorStepHeight = 0;
        int governorTicks = 0;
        /** A limit being found, one leg per tick: the next leg (-1 = none), the minimum so far, for what */
        int governorLeg = -1;
        float governorPartial = INFINITY;
        float governorNext[3] = {0, 0, 0};
        float governorNextHeight = 0;
        float governorNextRoll = 0, governorNextPitch = 0;
        float governorFrom[3], governorTo[3];
        static constexpr float GOVERNOR_YAW_RADIUS = 100;   // mm: a turn counts as this much speed per rad/s
        static constexpr float GOVERNOR_SAME_DIRECTION = 0.9986f;   // cos 3 deg
        static constexpr float GOVERNOR_SAME_HEIGHT = 2;    // mm
        static const int GOVERNOR_PERIOD = 5;
        float stabilityMargin = 0;

        // --- scratch ---
        BodyPose candidate;
        JointAngles angles;
        float point[3];
        float point2[3];
        float urgency[MAX_LEGS];
        bool considered[MAX_LEGS];
        /** liftLegs: urgent legs waiting for a neighbour to land - their other neighbours let them go first */
        bool waiting[MAX_LEGS];
        SupportPolygon polygon;
        LegClearance clearance;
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
        float tilted[3];
        float tiltedJ[3];
        float bodyI[3];
        /** isFeasible: each leg's top view segment end with the body at the candidate pose */
        float candidateEnd[MAX_LEGS][2];

        bool isMovingCommanded() const;
        void accelerate(float dt, float vx, float vy, float yawRate);
        static float approach(float value, float target, float step);
        float postureSpeed();
        float postureTargetHeight() const;
        bool shouldSettle() const;
        void updatePosture();
        bool isAtHeight(float height) const;
        bool areFeetSettled();
        void setRestNeutral();
        void startStages(float fromHeight, float toHeight);
        void restartStageHere();
        void setWalkingNeutral();
        void setStep(int step);

        bool isSteppingStuck() const;
        float stageHeight() const;
        void applyStage();
        bool nextStage();
        void moveBody(float dt);
        void moveHeight(float dz);
        const BodyPose& stepPose(float dt, float scale);
        bool isFeasible(const BodyPose& candidatePose);
        bool isFeasibleTilted(const BodyPose& candidatePose);
        bool infeasibleAt(int i);
        float legDistance(int i, const float* a, int j, const float* b, const Tilt& t);
        float legDistance(int i, float x, float y, float z, int j, float xj, float yj, float zj, const Tilt& t);
        bool isFootAllowed(int i, float x, float y, float z);
        bool isClearOf(int i, float x, float y, float z, int j, const float* footJ);
        void advanceSwings(float dt);
        void replanSwing(int i);
        bool wouldGetCloser(int i, const float* next);
        void swingPosition(int i, float* out);
        void jointSpaceSwingPosition(int i, float s, float* out);
        void liftLegs(float dt);
        void shiftBodyTowardsSupportWithout(int lifted, float dt);
        bool hasSwingingNeighbour(int i) const;
        bool hasWaitingNeighbour(int i) const;
        void rememberLiftOffset(int i);
        bool lift(int i);
        void startSwing(int i, float duration, float height);
        void putDown(int i);
        float swingTimeFor(int i, float minTime);
        float stepTimeFor(int i, const float* from, const float* to, float lift, float minTime);
        static float largestJointChange(const JointAngles& a, const JointAngles& b);
        float liftAheadFor(int i) const;
        void settleLegs();
        float neutralOffset(int i);
        /** @param predict also keep clear of where the neighbours will be when the foot lands */
        bool chooseFoothold(int i, float* out, bool predict = true);
        bool isFootholdClear(int i, const float* target, bool predict = true);
        float timeToLimit(int i);
        bool isLegFeasibleAt(int i, const BodyPose& at);
        void footAt(int i, const BodyPose& at, float* out);
        float footVelocityX(float x, float y) const;
        float footVelocityY(float x, float y) const;
        float reachAlongRay(int i, float x, float y, float z, float dx, float dy);
        float reachAlongRay(int i, float x, float y, float z, float dx, float dy, bool neighbours);
        bool isFootAllowedBy(int i, float x, float y, float z, bool neighbours);
        float governor(float vx, float vy, float yawRate);
        void tilt(float dt, float roll, float pitch);
        bool isTiltFeasible(float roll, float pitch);
        float governorLegLimit(int i, float vx, float vy, float yawRate);
        bool isReachableInBody(int i, float x, float y, float z);
        bool isReachableInLeg(int i, float x, float y, float z);
        bool isReachableInRealLeg(int i, float x, float y, float z);
        void levelLegToLeg(int i, float x, float y, float z, float* out, const Tilt& t);
        void legToLevelLeg(int i, float x, float y, float z, float* out, const Tilt& t);
        void neutralPoint(int i, float* out);
        bool computeNeutralPoint(int i, float bodyHeight, float* out);
        bool reachRange(int i, float bodyHeight, float c, float s, float& first, float& last);
        int reachEdge(int i, int inside, int direction, int samples, float c, float s, float z);
        bool isReachableAtSample(int i, int k, float c, float s, float z);
        bool updateNeutralPoints(float bodyHeight, const Tilt& tilt);
        bool isStableWithout(int lifted);
        float currentStabilityMargin();
        void updateFeet();
    };
}

#endif
