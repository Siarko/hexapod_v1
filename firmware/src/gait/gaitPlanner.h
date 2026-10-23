#ifndef GAIT_PLANNER_H2S_H
#define GAIT_PLANNER_H2S_H

#include "robotGeometry.h"
#include "legKinematics.h"
#include "supportPolygon.h"
#include "legClearance.h"
#include "gaitConfig.h"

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
        /**
         * STANCE: the foot on the ground. SWING: stepping. RAISED: out of the gait, off the ground (quadruped
         * mode: the front legs) - on its way up, held up, or on its way down to a foothold.
         */
        enum Phase { STANCE, SWING, RAISED };

        /**
         * RESTING: lying on the floor, legs straight out sideways (parallel), feet just above the floor -
         * the belly takes the weight. STANDING: walking; motion commands are ignored otherwise.
         * Transitions go in stages of ~STAGE_HEIGHT (20 mm): every foot steps to a foothold reachable over the whole
         * next stage (at most 115 mm out - less torque), then the body moves to the stage height on the
         * planted feet; loaded legs keep the walking coxa direction, the sideways rest points are reached
         * in the air while the belly carries the body. The feet never slide. See GaitPlanner.java.
         * RAISING_LEGS / LOWERING_LEGS: into / out of the quadruped mode (setQuadruped), standing.
         */
        enum Posture { RESTING, STANDING_UP, STANDING, LYING_DOWN, RAISING_LEGS, LOWERING_LEGS };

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
        /**
         * Stop and lie down on the floor (from STANDING or while standing up). In the quadruped mode (or on the
         * way into / out of it) the raised legs are put down first, the mode is left.
         */
        void lieDown();
        Posture getPosture() const { return posture; }

        /**
         * Walk on four legs (true): standing, the four legs left step to their quadruped neutral points, then
         * the front legs go up one after the other and stay there - or back on six (false): the front legs
         * down one after the other, then every foot to the six legs neutral points. Asked while lying or
         * standing up: it happens once standing. A transition always finishes; the other one follows.
         */
        void setQuadruped(bool on);
        /** In the quadruped mode: the front legs held up (STANDING) */
        bool isQuadruped() const { return quad; }
        bool isQuadrupedWanted() const { return quadWanted; }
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
        const float* getNeutralPoint(int i) const { return neutral[i]; }
        /** 1 = moving at the commanded speed, 0 = blocked by a leg's range of motion */
        float getSpeedScale() const { return speedScale; }
        /** The speed governor's share of the command in the last tick (1 = not limited) */
        float getGovernorScale() const { return governorScale; }
        /** Distance of the centre of mass from the edge of the support polygon, mm (negative = falling) */
        float getStabilityMargin() const { return stabilityMargin; }
        /** No reachable neutral foot point at the current height - the neutral points were not updated */
        bool hasNeutralError() const { return neutralError; }
        /** The stability margin in force, mm: on four legs quadStabilityMargin, else minStabilityMargin */
        float getMinStabilityMargin() const { return requiredMargin(); }

        /**
         * Dance: turn the joints of raised leg i from the raised pose (rad: coxa counter-clockwise, femur down, tibia
         * bent more) - followed at raisedOffsetSpeed, within the servo travel, only while standing on four legs
         */
        void setRaisedOffset(int i, float coxa, float femur, float tibia){
            raises[i].offsetWanted[0] = coxa;
            raises[i].offsetWanted[1] = femur;
            raises[i].offsetWanted[2] = tibia;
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
        /** @param value stance time at least this many swings (0 = no governor) */
        GaitPlanner& setGovernorK(float value){ config.governorK = value; governorCachedLimit = NAN; governorLeg = -1; return *this; }
        /** The tuning - see GaitConfig */
        GaitConfig& getConfig(){ return config; }
        const GaitConfig& getConfig() const { return config; }

    private:
        GaitConfig config;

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
        /** A leg's swing: from start to target (level body frame) over time s, lifted by lift mm */
        struct Swing{
            float start[3];
            float target[3];
            /** 0 = lift-off .. 1 = landed */
            float progress;
            float lift;
            /** Duration of the current swing, s */
            float time;
            /** The shortest it was allowed to take (swingDuration or settleSwingDuration) - for a replan */
            float minTime;
            /** The swing puts the foot straight down where it was held (putDown) */
            bool down;
            /** Ticks a neighbour in its way has held it (see SWING_HOLD_REPLAN_TICKS) */
            int heldTicks;
            /** Duration of the leg's last walking swing, s (0 = none yet) */
            float lastWalkTime;
            /** How far behind its neutral point (along the foot's motion) the leg was last lifted, mm */
            float liftBehind;
        };
        /** Each leg's swing (the current one, SWING legs) and what its walking swings leave behind */
        Swing swings[MAX_LEGS];
        /** Joint angles of each leg's current foot position (coxa, femur, tibia) - the joint speed limit */
        float jointNow[MAX_LEGS][3];
        float neutral[MAX_LEGS][3];
        float neutralHeight = NAN;
        float neutralRoll = NAN, neutralPitch = NAN;
        bool neutralError = false;
        /** reachRange: middle of the last range found for each leg, in samples (-1 = none) - only a starting point */
        int reachHint[MAX_LEGS];
        /** Legs the quadruped mode raises: the front pair (the largest mount y) */
        int raiseMask = 0;
        /** Quadruped mode wanted (setQuadruped) / in it (the legs of raiseMask held up, STANDING) */
        bool quadWanted = false, quad = false;
        /** lieDown() in the quadruped mode: lie down once the legs are down */
        bool lieDownPending = false;
        /** The neutral points of the four legs stance (and the raised legs' own ones, where they are put down) */
        bool quadNeutral = false;
        bool neutralCachedQuad = false;
        /** swayNeed: the direction of the shift (world frame) */
        float swayX = 0, swayY = 0;
        /** On four legs a due leg waits for the body shift: the body does not follow the command meanwhile */
        bool swayHold = false;
        /** On four legs: the leg the body shifts for (-1 = none) and the last leg of the crawl that stepped */
        int swayLeg = -1;
        int crawlLast = -1;
        /** How far shiftBody moved the body since the last motion command (level body frame), mm - see settleShifting */
        float bodyShiftX = 0, bodyShiftY = 0;
        /** A RAISED leg (quadruped mode: the front legs) */
        struct Raise{
            /** 0 = on the ground .. 1 = held up */
            float progress;
            /** +1 raising, -1 lowering, 0 still */
            int direction;
            /** The foot on the ground where the path starts / ends and above it (level body frame) */
            float ground[3];
            float lifted[3];
            /** Joint angles at lifted (coxa, femur, tibia) - the path turns them to the raised pose */
            float from[3];
            /** Dance (setRaisedOffset): the joints turned from the raised pose (rad, coxa / femur / tibia), wanted and now */
            float offsetWanted[3];
            float offset[3];
        };
        /** RAISED legs: each leg's way up / down and its dance offset */
        Raise raises[MAX_LEGS];
        /** Dance (setHeightBob): the body height moved from its base (mm), wanted and now (rate limited) */
        float heightBobWanted = 0, heightBob = 0;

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
         * Neutral points: for this body height (NaN = the current one) and coxa direction, blended from
         * 0 = straight out sideways (rest) to 1 = the coxa centre (walking)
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
        /** Body tilt wanted (setBodyTilt), rad */
        float tiltRoll = 0, tiltPitch = 0;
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
        /** crawlNext: the four legs, their position along the motion and side of it, the order */
        int crawlLegs[4];
        float crawlKey[4];
        float crawlSide[4];
        int crawlOrder[4];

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
        float quadEntryHeight() const;
        bool isStill() const;
        bool raiseNextLeg();
        bool lowerNextLeg();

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
        /** The neighbours of leg i: the next legs either way that are not RAISED (i + 1, i - 1 on six legs) */
        int nextLeg(int i) const;
        int previousLeg(int i) const;
        int neighbour(int i, int k) const { return k > 0 ? nextLeg(i) : previousLeg(i); }
        void advanceSwings(float dt);
        void replanSwing(int i);
        bool wouldGetCloser(int i, const float* next);
        void swingPosition(int i, float* out);
        void jointSpaceSwingPosition(int i, float s, float* out);
        void startRaise(int i, const float* ground, int direction);
        void advanceRaised(float dt);
        bool hasRaisedOffset(int i) const;
        /** Settling steps standing (slow) or in a posture transition (as walking steps), s */
        float settleDuration() const { return posture == STANDING ? config.settleSwingDuration : config.postureSwingDuration; }
        void moveHeightBob(float dt);
        void raisedAngles(int i, JointAngles& out) const;
        void raisedFoot(int i);
        void liftLegs(float dt);
        float requiredMargin() const;
        bool hasRaisedLegs() const;
        void shiftBodyTowardsSupportWithout(int lifted, float dt);
        void liftLegsOnFour(float dt);
        int crawlNext();
        void swapCrawl(int a, int b);
        static int indexIn(const int* order, int leg);
        bool isAgainstMotion(float dx, float dy) const;
        float behindNeutral(int i);
        float swayNeed(int lifted);
        bool swayFor(int lifted, float dt);
        bool shiftBody(float dx, float dy, float dt);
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
        void settleShifting();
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
        void centreQuadrupedNeutral(float bodyHeight, float (*points)[3]);
        bool isQuadrupedShiftReachable(float bodyHeight, float (*points)[3], float dx, float dy);
        bool isStableWithout(int lifted);
        float currentStabilityMargin();
        void updateFeet();
    };
}

#endif
