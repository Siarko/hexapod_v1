#include "gaitPlanner.h"
#include "frames.h"
#include <float.h>

namespace Gait {

    /** Iterations of every bisection search - 2^-12 of the searched range */
    static const int SEARCH_ITERATIONS = 12;
    /** Longest distance searched along a ray when looking for the edge of a leg's reach, mm */
    static const float RAY_LENGTH = 150;
    static const float MIN_BODY_HEIGHT = 5;
    static const float EPSILON = 1e-4f;
    /** A posture transition counts as at its target height within this, mm */
    static const float HEIGHT_TOLERANCE = 0.05f;
    /**
     * Height change per posture transition stage (one step of every foot each), mm, and stage count limits:
     * 20 -> 50 mm is two stages - feet in and up half way, then the walking footholds and up the rest
     */
    static const float STAGE_HEIGHT = 20;
    static const int MIN_STAGES = 2;
    static const int MAX_STAGES = 4;
    /**
     * Loaded transition footholds: the middle of the reach common to the stage's start and end height, but
     * not further out than this, mm (less torque when the body is low), and this far from the inner edge, mm
     */
    static const float TRANSITION_RADIUS = 115;
    static const float TRANSITION_MARGIN = 8;   // more than settleTolerance: a foot left within it stays reachable

    /** A posture stepping step that makes no progress for this long goes on anyway, s */
    static const float STEP_TIMEOUT = 3;
    /** Plans keep this far from the servo limits, radians - rounding at the edge of reach, servo inaccuracy */
    static const float SERVO_MARGIN = (float)(1 * (M_PI / 180.0));
    /** Look-ahead of the time to limit, s - beyond liftAheadTime the exact value does not matter */
    static const float URGENCY_HORIZON = 1.5f;
    /** Step of that look-ahead, s (marching: a foot path can leave the reachable area and come back) */
    static const float URGENCY_STEP = 0.1f;
    /** Bisection steps of timeToLimit: 3 ms is plenty to order the legs (more steps cost the ESP32 its slowest ticks) */
    static const int URGENCY_SEARCH_ITERATIONS = 5;
    /** Speed of the automatic body shift towards the remaining feet before a leg can be lifted, mm/s */
    static const float BODY_SHIFT_SPEED = 20;
    /** A swing leg held this many ticks by a neighbour in its way picks a new foothold */
    static const int SWING_HOLD_REPLAN_TICKS = 3;
    /** reachRange: coarse scan step when looking for a reachable sample, samples (4 mm) */
    static const int REACH_COARSE_STEP = 8;
    /** Lift over a swing: t (1 - t) (2 - t) scaled to a peak of 1 - up faster after lift-off, highest at 42 % */
    static const float LIFT_SHAPE = 2.5980762f;
    /** Settling (and posture) steps are this much lower than walking steps, but at least settleStepHeight, mm */
    static const float SETTLE_STEP_LOWER = 5;
    /** maxStepHeight searches up to this, mm */
    static const float MAX_STEP_SEARCH = 60;
    /** Peak / average speed of the swing's horizontal move (smoothstep) */
    static const float SWING_MOVE_PEAK = 1.5f;
    /** Peak / average speed of the lift right after lift-off: d/dt of LIFT_SHAPE t (1 - t) (2 - t) at 0 */
    static const float SWING_LIFT_PEAK = 2 * LIFT_SHAPE;
    /**
     * A stance foot goes at most this far beyond comfortRadius from its neutral point - further the body
     * waits, mm (before: dragged to ~95 mm at 160 mm/s and 80 mm body height, where neither the leg could
     * find a foothold nor its neighbour lift)
     */
    static const float STANCE_OFFSET_MARGIN = 10;
    /** Speed scale below this: the body is blocked, waiting for the legs */
    static const float BLOCKED_SCALE = 0.05f;
    /** Below this rotation (rad) a body move is a straight line - the arc formula would divide by ~0 */
    static const float ARC_MIN_TURN = 1e-4f;
    /** Raising a leg: this share of the way lifts the foot straight up, the rest turns the joints to the raised pose */
    static const float RAISE_LIFT_SHARE = 0.25f;
    /** On four legs the body shifts this much further than the stability margin needs before a lift, mm */
    static const float SWAY_EXTRA = 3;
    /** Below this body speed (mm/s) the crawl order is the one for turning in place */
    static const float CRAWL_MIN_SPEED = 2;
    /** sin 45 deg: |sin 2 x direction| above it = within 22.5 deg of a diagonal */
    static const float DIAGONAL_SIN = 0.7071f;
    /** How fast the body tilts, rad/s */
    static const float TILT_RATE = (float)(45 * M_PI / 180);
    /** Bisection steps of a tilt step blocked by the reach: 1/64 of a step is enough (12 made slow ticks on the ESP32) */
    static const int TILT_SEARCH_ITERATIONS = 6;
    /** The neutral points and the governor's limit are found again when the tilt changes by this, rad */
    static const float SAME_TILT = (float)(1 * M_PI / 180);
    /** A leg that blocks levelling steps only if its neutral point is at least this far, mm */
    static const float SETTLE_MIN_OFFSET = 2;
    /** Governor, mm: a turn counts as this much speed per rad/s */
    static const float GOVERNOR_YAW_RADIUS = 100;
    /** cos 3 deg */
    static const float GOVERNOR_SAME_DIRECTION = 0.9986f;
    /** Governor: its limit is found again when the body height changes by this (mm), at most every this many ticks */
    static const float GOVERNOR_SAME_HEIGHT = 2;
    static const int GOVERNOR_PERIOD = 5;

    static float clampf(float value, float min, float max){
        return GaitMath::maxf(min, GaitMath::minf(max, value));
    }

    static void copy3(const float* from, float* to){
        to[0] = from[0];
        to[1] = from[1];
        to[2] = from[2];
    }

    GaitPlanner::GaitPlanner(const LegKinematics& kinematics, const LegMount* legs, const JointLimits* limits, int legCount)
        : kinematics(kinematics), legs(legs), limits(limits),
          legCount(legCount > MAX_LEGS ? MAX_LEGS : legCount), clearance(kinematics){
        for(int i = 0; i < MAX_LEGS; i++){
            phase[i] = STANCE;
            swings[i].progress = 0;
            swings[i].lift = 0;
            swings[i].time = config.swingDuration;
            swings[i].heldTicks = 0;
            reachHint[i] = -1;
            swings[i].minTime = config.swingDuration;
            swings[i].lastWalkTime = 0;
            swings[i].liftBehind = 0;
            swings[i].down = false;
            jointNow[i][0] = jointNow[i][1] = jointNow[i][2] = 0;
            raises[i].progress = 0;
            raises[i].direction = 0;
            for(int k = 0; k < 3; k++){
                footWorld[i][k] = footBody[i][k] = footLeg[i][k] = 0;
                swings[i].start[k] = swings[i].target[k] = neutral[i][k] = 0;
                raises[i].ground[k] = raises[i].lifted[k] = raises[i].from[k] = 0;
                raises[i].offsetWanted[k] = raises[i].offset[k] = 0;
            }
        }
        // the quadruped mode raises the front pair: the largest mount y
        float front = -FLT_MAX;
        for(int i = 0; i < this->legCount; i++){
            front = GaitMath::maxf(front, legs[i].y);
        }
        for(int i = 0; i < this->legCount; i++){
            if(legs[i].y == front){
                raiseMask |= 1 << i;
            }
        }
    }

    bool GaitPlanner::reset(float bodyHeight){
        posture = STANDING;
        quadWanted = quad = quadNeutral = lieDownPending = swayHold = false;
        swayLeg = crawlLast = -1;
        heightBob = heightBobWanted = 0;
        for(int i = 0; i < legCount; i++){
            for(int j = 0; j < 3; j++){
                raises[i].offset[j] = raises[i].offsetWanted[j] = 0;
            }
        }
        bodyShiftX = bodyShiftY = 0;
        neutralSpecHeight = NAN;
        neutralBlend = 1;
        neutralTransition = false;
        heightSpeed = 0;
        // same cache rule as neutralPoint(), but a failure is reported here
        if((fabsf(neutralHeight - bodyHeight) > 0.5f || isnan(neutralHeight) || !isnan(neutralCachedSpec)
                || neutralCachedBlend != neutralBlend || neutralCachedTransition || neutralCachedQuad
                || !(fabsf(neutralRoll) < SAME_TILT && fabsf(neutralPitch) < SAME_TILT))
                && !updateNeutralPoints(bodyHeight, levelTilt)){
            return false;
        }
        neutralError = false;
        pose.set(0, 0, bodyHeight, 0);
        poseTilt.set(0, 0);
        reachTilt = poseTilt;
        tiltRoll = tiltPitch = 0;
        tiltBlockingLeg = -1;
        for(int i = 0; i < legCount; i++){
            neutralPoint(i, point);
            Frames::levelToWorld(pose, point[0], point[1], point[2], footWorld[i]);
            phase[i] = STANCE;
            swings[i].liftBehind = 0;
        }
        commandVx = commandVy = commandYawRate = 0;
        idleTime = 0;
        speedScale = 1;
        updateFeet();
        stabilityMargin = currentStabilityMargin();
        return true;
    }

    bool GaitPlanner::resetResting(){
        if(!reset(config.restHeight - config.restFootLift)){
            return false;
        }
        posture = RESTING;
        setRestNeutral();
        if(!updateNeutralPoints(neutralSpecHeight, poseTilt)){
            reset(config.restHeight - config.restFootLift);
            return false;
        }
        for(int i = 0; i < legCount; i++){
            neutralPoint(i, point);
            Frames::levelToWorld(pose, point[0], point[1], point[2], footWorld[i]);
        }
        updateFeet();
        stabilityMargin = currentStabilityMargin();
        return true;
    }

    void GaitPlanner::standUp(float bodyHeight){
        lieDownPending = false;
        standHeight = GaitMath::minf(bodyHeight, config.maxBodyHeight);
        if(posture == RESTING || posture == LYING_DOWN){
            posture = STANDING_UP;
            setStep(0);
        }
    }

    void GaitPlanner::lieDown(){
        if(quad || posture == RAISING_LEGS || posture == LOWERING_LEGS){
            quadWanted = false;
            lieDownPending = true;
            return;
        }
        if(posture == STANDING || posture == STANDING_UP){
            posture = LYING_DOWN;
            setStep(0);
        }
    }

    void GaitPlanner::setQuadruped(bool on){
        quadWanted = on;
        if(on){
            lieDownPending = false;
        }
    }

    void GaitPlanner::tick(float dt, float vx, float vy, float vz, float yawRate){
        lastDt = dt;
        bool standing = posture == STANDING;
        // the tilt first (it has priority), walking takes the reach left; the posture
        // transitions level the body first
        tilt(dt, standing ? tiltRoll : 0, standing ? tiltPitch : 0);
        if(standing){
            governorScale = governor(vx, vy, yawRate);
            vx *= governorScale;
            vy *= governorScale;
            yawRate *= governorScale;
        }else{
            governorScale = 1;
        }
        accelerate(dt, standing ? vx : 0, standing ? vy : 0, standing ? yawRate : 0);
        heightSpeed = approach(heightSpeed, standing ? vz : postureSpeed(),
                               (standing ? config.maxHeightAcceleration : config.postureHeightAcceleration) * dt);

        heightLimited = false;
        if(heightSpeed != 0){
            moveHeight(dt * heightSpeed);
        }
        if(heightBob != 0 || heightBobWanted != 0){
            moveHeightBob(dt);
        }
        moveBody(dt);
        advanceSwings(dt);
        advanceRaised(dt);
        if(isMovingCommanded()){
            idleTime = 0;
            bodyShiftX = bodyShiftY = 0;
            liftLegs(dt);
        }else{
            idleTime += dt;
            swayLeg = -1;
            if(shouldSettle()){
                settleLegs();
            }
        }
        updatePosture();
        updateFeet();
        stabilityMargin = currentStabilityMargin();
    }

    /**
     * Body tilt towards (roll, pitch) by at most TILT_RATE, as far as isFeasible allows (stance feet reachable,
     * clear of the neighbours...) - levelling too: the feet may have stepped since the body tilted.
     */
    void GaitPlanner::tilt(float dt, float roll, float pitch){
        if(pose.roll == roll && pose.pitch == pitch){
            tiltBlockingLeg = -1;
            return;
        }
        // straight towards the target (both angles together), at most TILT_RATE
        float step = TILT_RATE * dt;
        float dr = roll - pose.roll, dp = pitch - pose.pitch;
        float distance = (float)GaitMath::sqrt(dr * dr + dp * dp);
        float nextRoll = roll, nextPitch = pitch;
        if(distance > step){
            nextRoll = pose.roll + dr * step / distance;
            nextPitch = pose.pitch + dp * step / distance;
        }
        currentStabilityMargin(); // builds the support polygon used by isFeasible
        tiltBlockingLeg = -1;
        if(!isTiltFeasible(nextRoll, nextPitch)){
            if(roll == 0 && pitch == 0 && infeasibleLeg >= 0 && neutralOffset(infeasibleLeg) > SETTLE_MIN_OFFSET){
                tiltBlockingLeg = infeasibleLeg;
            }
            // beyond the reach: towards the furthest feasible tilt on the way from level to the candidate - the
            // body slides along the edge of its reach towards the target (a step towards a target beyond it would
            // find nothing feasible and the body would stick)
            float lo = 0, hi = 1;
            for(int i = 0; i < TILT_SEARCH_ITERATIONS; i++){
                float mid = (lo + hi) / 2;
                if(isTiltFeasible(nextRoll * mid, nextPitch * mid)){
                    lo = mid;
                }else{
                    hi = mid;
                }
            }
            // at most a step from here, and only as far as feasible on the way (the way from level is not
            // always feasible now: the feet may have stepped while the body was tilted)
            float aimRoll = nextRoll * lo, aimPitch = nextPitch * lo;
            dr = aimRoll - pose.roll;
            dp = aimPitch - pose.pitch;
            distance = (float)GaitMath::sqrt(dr * dr + dp * dp);
            if(distance > step){
                dr *= step / distance;
                dp *= step / distance;
            }
            lo = 0;
            hi = 1;
            if(!isTiltFeasible(pose.roll + dr, pose.pitch + dp)){
                for(int i = 0; i < TILT_SEARCH_ITERATIONS; i++){
                    float mid = (lo + hi) / 2;
                    if(isTiltFeasible(pose.roll + dr * mid, pose.pitch + dp * mid)){
                        lo = mid;
                    }else{
                        hi = mid;
                    }
                }
            }else{
                lo = 1;
            }
            nextRoll = pose.roll + dr * lo;
            nextPitch = pose.pitch + dp * lo;
        }
        pose.roll = nextRoll;
        pose.pitch = nextPitch;
        poseTilt.set(pose.roll, pose.pitch);
        reachTilt = poseTilt;
    }

    bool GaitPlanner::isTiltFeasible(float roll, float pitch){
        candidate = pose;
        candidate.roll = roll;
        candidate.pitch = pitch;
        return isFeasible(candidate);
    }

    GaitPlanner& GaitPlanner::setBodyTilt(float roll, float pitch){
        float angle = (float)GaitMath::sqrt(roll * roll + pitch * pitch);
        if(angle > config.maxTilt){
            roll *= config.maxTilt / angle;
            pitch *= config.maxTilt / angle;
        }
        tiltRoll = roll;
        tiltPitch = pitch;
        return *this;
    }

    void GaitPlanner::accelerate(float dt, float vx, float vy, float yawRate){
        float dx = vx - commandVx, dy = vy - commandVy;
        float change = (float)GaitMath::sqrt(dx * dx + dy * dy);
        float limit = config.maxAcceleration * dt;
        if(change <= limit){
            commandVx = vx;
            commandVy = vy;
        }else{
            commandVx += dx * limit / change;
            commandVy += dy * limit / change;
        }
        commandYawRate = approach(commandYawRate, yawRate, config.maxYawAcceleration * dt);
    }

    float GaitPlanner::approach(float value, float target, float step){
        if(fabsf(target - value) <= step){
            return target;
        }
        return value + (target > value ? step : -step);
    }

    /** Height speed a posture transition wants: towards its target, slowing down to arrive (v = sqrt(2 a d)) */
    float GaitPlanner::postureSpeed(){
        float target = postureTargetHeight();
        if(isnan(target)){
            return 0;
        }
        float distance = target - pose.z;
        if(fabsf(distance) < HEIGHT_TOLERANCE){
            return 0;
        }
        float speed = GaitMath::minf(config.postureHeightSpeed, (float)GaitMath::sqrt(2 * config.postureHeightAcceleration * fabsf(distance)));
        return distance > 0 ? speed : -speed;
    }

    /** NaN: the current step does not move the body */
    float GaitPlanner::postureTargetHeight() const {
        switch(posture){
            case LYING_DOWN:
                return postureStep == 2 ? stageHeight() : postureStep == 3 ? config.restHeight - config.restFootLift : NAN;
            case STANDING_UP:
                return postureStep == 2 ? stageHeight() : NAN;
            case RAISING_LEGS:
                return postureStep == 0 ? quadEntryHeight() : NAN;
            default:
                return NAN;
        }
    }

    /** Standing still: after settleDelay. Posture transitions: in their stepping steps */
    bool GaitPlanner::shouldSettle() const {
        if(tiltBlockingLeg >= 0){
            return true;
        }
        switch(posture){
            case STANDING:
                // not while the stick tilts the body: the neutral points move with the tilt, the feet would
                // shuffle (standing tilted they stay put)
                return idleTime > config.settleDelay && tiltRoll == 0 && tiltPitch == 0;
            case LYING_DOWN:
                return postureStep == 1 || postureStep == 4;
            case STANDING_UP:
                return postureStep == 1 || postureStep == 3;
            case RAISING_LEGS:
                return postureStep == 1;
            case LOWERING_LEGS:
                return postureStep == 2;
            default:
                return false;
        }
    }

    void GaitPlanner::setStep(int step){
        postureStep = step;
        postureStepTime = 0;
    }

    /**
     * A stepping step that can't finish (a foothold blocked by a neighbour already in place) must not keep
     * the robot stepping forever: after STEP_TIMEOUT with no leg in the air the transition goes on
     */
    bool GaitPlanner::isSteppingStuck() const {
        if(postureStepTime < STEP_TIMEOUT){
            return false;
        }
        for(int i = 0; i < legCount; i++){
            if(phase[i] == SWING || (phase[i] == RAISED && raises[i].direction != 0)){
                return false;
            }
        }
        return true;
    }

    /** Walking neutral points for the current height */
    void GaitPlanner::setWalkingNeutral(){
        neutralSpecHeight = NAN;
        neutralBlend = 1;
        neutralTransition = false;
    }

    /** The rest points: straight out sideways, middle of the reach at restHeight - only ever reached unloaded */
    void GaitPlanner::setRestNeutral(){
        neutralSpecHeight = config.restHeight;
        neutralBlend = 0;
        neutralTransition = false;
    }

    /** Plan the stages from fromHeight to toHeight */
    void GaitPlanner::startStages(float fromHeight, float toHeight){
        stageStartHeight = fromHeight;
        stageEndHeight = toHeight;
        stageCount = (int)ceil(fabsf(toHeight - fromHeight) / STAGE_HEIGHT);
        stageCount = stageCount < MIN_STAGES ? MIN_STAGES : stageCount > MAX_STAGES ? MAX_STAGES : stageCount;
        stage = 1;
        applyStage();
    }

    float GaitPlanner::stageHeight() const {
        return stageStartHeight + (stageEndHeight - stageStartHeight) * stage / stageCount;
    }

    /** Neutral points of the current stage (the body is where it starts): walking direction, reachable over the stage */
    void GaitPlanner::applyStage(){
        neutralSpecHeight = stageHeight();
        neutralSpecFrom = pose.z;
        neutralBlend = 1;
        neutralTransition = true;
    }

    /** A leg's reach stopped the body inside a stage: footholds for where the body is */
    void GaitPlanner::restartStageHere(){
        neutralSpecHeight = pose.z;
        neutralSpecFrom = pose.z;
        setStep(1);
    }

    /** Stage step 2 done: next stage, or true if it was the last one */
    bool GaitPlanner::nextStage(){
        if(stage >= stageCount){
            return true;
        }
        stage++;
        applyStage();
        setStep(1);
        return false;
    }

    /**
     * LYING_DOWN  0: wait until the body has stopped, plan stages down to restHeight / sideways
     *             1: every foot steps to the stage's neutral point
     *             2: body to the stage height on the planted feet; next stage -> 1
     *             3: lower restFootLift more (the belly takes the weight)
     *             4: the unloaded feet step out to the rest points -> RESTING
     * STANDING_UP 0: wait until the body has stopped, plan stages up (from restHeight when resting: the
     *                first step pulls the hovering feet in before they load)
     *             1, 2: as above
     *             3: at standHeight the feet step to the walking neutral points -> STANDING
     * A stepping step (1, 3, 4) stuck for STEP_TIMEOUT goes on anyway (isSteppingStuck).
     * If a leg's reach stops the body in step 2: neutral points of where the body is, step 1 again.
     * Lying down turns the legs sideways (blend 0) only in step 4, standing up turns them to the walking
     * direction in its first, unloaded step.
     */
    void GaitPlanner::updatePosture(){
        postureStepTime += lastDt;
        switch(posture){
            case LYING_DOWN:
                if(postureStep == 0 && !isMovingCommanded() && heightSpeed == 0 && pose.isLevel()){
                    startStages(pose.z, config.restHeight);
                    setStep(1);
                }else if(postureStep == 1 && (areFeetSettled() || isSteppingStuck())){
                    setStep(2);
                }else if(postureStep == 2){
                    if(isAtHeight(stageHeight())){
                        if(nextStage()){
                            setStep(3);
                        }
                    }else if(heightLimited){
                        restartStageHere();
                    }
                }else if(postureStep == 3 && isAtHeight(config.restHeight - config.restFootLift)){
                    setRestNeutral();
                    setStep(4);
                }else if(postureStep == 4 && (areFeetSettled() || isSteppingStuck())){
                    posture = RESTING;
                }
                break;
            case STANDING_UP:
                if(postureStep == 0 && heightSpeed == 0 && pose.isLevel()){
                    startStages(GaitMath::maxf(pose.z, config.restHeight), standHeight);
                    setStep(1);
                }else if(postureStep == 1 && (areFeetSettled() || isSteppingStuck())){
                    setStep(2);
                }else if(postureStep == 2){
                    if(isAtHeight(stageHeight())){
                        if(nextStage()){
                            setWalkingNeutral();
                            setStep(3);
                        }
                    }else if(heightLimited){
                        restartStageHere();
                    }
                }else if(postureStep == 3 && (areFeetSettled() || isSteppingStuck())){
                    posture = STANDING;
                    idleTime = 0;
                }
                break;
            case STANDING:
                if(quadWanted != quad){
                    posture = quadWanted ? RAISING_LEGS : LOWERING_LEGS;
                    setStep(0);
                }else if(lieDownPending){
                    lieDownPending = false;
                    lieDown();
                }
                break;
            case RAISING_LEGS:
                // (0) into the four legs height range on six legs first
                if(postureStep == 0 && isAtHeight(quadEntryHeight()) && isStill()){
                    quadNeutral = true;
                    setStep(1);
                }else if(postureStep == 1 && (areFeetSettled() || isSteppingStuck())){
                    setStep(2);
                }else if(postureStep == 2 && raiseNextLeg()){
                    quad = true;
                    governorCachedLimit = NAN;
                    posture = STANDING;
                    idleTime = 0;
                }
                break;
            case LOWERING_LEGS:
                if(postureStep == 0 && isStill()){
                    setStep(1);
                }else if(postureStep == 1 && lowerNextLeg()){
                    quad = false;
                    governorCachedLimit = NAN;
                    quadNeutral = false;
                    setStep(2);
                }else if(postureStep == 2 && (areFeetSettled() || isSteppingStuck())){
                    posture = STANDING;
                    idleTime = 0;
                }
                break;
            default:
                break;
        }
    }

    /** The height the way into the quadruped mode moves the body to: the current one within the range */
    float GaitPlanner::quadEntryHeight() const {
        return clampf(pose.z, config.quadMinHeight, GaitMath::minf(config.maxBodyHeight, config.quadMaxHeight));
    }

    /** The body stopped, level, no leg stepping */
    bool GaitPlanner::isStill() const {
        if(isMovingCommanded() || heightSpeed != 0 || !pose.isLevel()){
            return false;
        }
        for(int i = 0; i < legCount; i++){
            if(phase[i] == SWING){
                return false;
            }
        }
        return true;
    }

    /**
     * Raising step 2: the legs of raiseMask go up one after the other, each once the others keep the centre
     * of mass inside their support (the body shifts towards it before). True when all are held up.
     */
    bool GaitPlanner::raiseNextLeg(){
        for(int i = 0; i < legCount; i++){
            if((raiseMask & (1 << i)) == 0){
                continue;
            }
            if(phase[i] == RAISED){
                if(raises[i].direction != 0){
                    return false;
                }
                continue;
            }
            if(isStableWithout(i)){
                startRaise(i, footBody[i], 1);
            }else{
                shiftBodyTowardsSupportWithout(i, lastDt);
            }
            return false;
        }
        return true;
    }

    /**
     * Lowering step 1: the raised legs go down one after the other (the last raised first) to their six legs
     * neutral points - waiting while a neighbour is in the way. True when all are on the ground.
     */
    bool GaitPlanner::lowerNextLeg(){
        for(int i = legCount - 1; i >= 0; i--){
            if(phase[i] != RAISED){
                continue;
            }
            if(raises[i].direction != 0){
                return false;
            }
            neutralPoint(i, nextSwing);
            // down from the raised pose itself (the dance's offsets back to none first: the path starts there)
            if(hasRaisedOffset(i)){
                return false;
            }
            if(isFootAllowed(i, nextSwing[0], nextSwing[1], nextSwing[2])){
                startRaise(i, nextSwing, -1);
            }
            return false;
        }
        return true;
    }

    bool GaitPlanner::isAtHeight(float height) const {
        return fabsf(pose.z - height) < HEIGHT_TOLERANCE && heightSpeed == 0;
    }

    /** Every foot on the ground at its neutral point */
    bool GaitPlanner::areFeetSettled(){
        for(int i = 0; i < legCount; i++){
            if(phase[i] == RAISED){
                continue;
            }
            if(phase[i] != STANCE || neutralOffset(i) > config.settleTolerance){
                return false;
            }
        }
        return true;
    }

    bool GaitPlanner::isMovingCommanded() const {
        return commandVx != 0 || commandVy != 0 || commandYawRate != 0;
    }

    // ---------------------------------------------------------------- body motion

    void GaitPlanner::moveBody(float dt){
        if(!isMovingCommanded()){
            speedScale = 1;
            swayHold = false;
            return;
        }
        if(swayHold){
            speedScale = 0;
            return;
        }
        currentStabilityMargin();   // builds the support polygon used by isFeasible
        float scale = 1;
        if(!isFeasible(stepPose(dt, 1))){
            // Bisection: lo is always feasible (current pose), hi never is
            float lo = 0, hi = 1;
            for(int i = 0; i < SEARCH_ITERATIONS; i++){
                float mid = (lo + hi) / 2;
                if(isFeasible(stepPose(dt, mid))){
                    lo = mid;
                }else{
                    hi = mid;
                }
            }
            scale = lo;
        }
        speedScale = scale;
        if(scale > 0){
            pose = stepPose(dt, scale);
        }
    }

    void GaitPlanner::moveHeight(float dz){
        float top = quad ? GaitMath::minf(config.maxBodyHeight, config.quadMaxHeight) : config.maxBodyHeight;
        if(dz > 0 && pose.z + dz > top){
            dz = GaitMath::maxf(0, top - pose.z);
        }
        if(quad && dz < 0 && pose.z + dz < config.quadMinHeight){
            dz = GaitMath::minf(0, config.quadMinHeight - pose.z);
        }
        currentStabilityMargin();   // builds the support polygon used by isFeasible
        float lo = 0, hi = 1;
        candidate = pose;
        candidate.z = GaitMath::maxf(MIN_BODY_HEIGHT, pose.z + dz);
        if(!isFeasible(candidate)){
            heightLimited = true;
            for(int i = 0; i < SEARCH_ITERATIONS; i++){
                float mid = (lo + hi) / 2;
                candidate = pose;
                candidate.z = GaitMath::maxf(MIN_BODY_HEIGHT, pose.z + dz * mid);
                if(isFeasible(candidate)){
                    lo = mid;
                }else{
                    hi = mid;
                }
            }
            candidate = pose;
            candidate.z = GaitMath::maxf(MIN_BODY_HEIGHT, pose.z + dz * lo);
        }
        pose.z = candidate.z;
    }

    /** Pose after moving for dt with the commanded velocity scaled by scale, written to the shared candidate */
    const BodyPose& GaitPlanner::stepPose(float dt, float scale){
        float c, s;
        pose.toWorldTrig(c, s);
        float dx = commandVx * scale * dt;
        float dy = commandVy * scale * dt;
        float turn = commandYawRate * scale * dt;
        if(fabsf(turn) > ARC_MIN_TURN){
            // constant velocity in the body frame while it turns: an arc
            float sinTurn = (float)GaitMath::sin(turn) / turn;
            float versTurn = (1 - (float)GaitMath::cos(turn)) / turn;
            float ax = dx * sinTurn - dy * versTurn;
            float ay = dx * versTurn + dy * sinTurn;
            dx = ax;
            dy = ay;
        }
        return candidate.set(
            pose.x + dx * c - dy * s,
            pose.y + dx * s + dy * c,
            pose.z,
            pose.yaw + turn,
            pose.roll,
            pose.pitch);
    }

    /**
     * Stance feet and landing points of swing legs must stay reachable (swing feet move with the body,
     * only a height change moves their landing point) and neighbouring legs must keep their clearance -
     * or at least not get any closer if they already are too close.
     */
    bool GaitPlanner::isFeasible(const BodyPose& candidatePose){
        candidateTilt.set(candidatePose.roll, candidatePose.pitch);
        reachTilt = candidateTilt;
        bool feasible = isFeasibleTilted(candidatePose);
        reachTilt = poseTilt;
        return feasible;
    }

    /** isFeasible with reachTilt set to the candidate's tilt */
    bool GaitPlanner::isFeasibleTilted(const BodyPose& candidatePose){
        infeasibleLeg = -1;
        for(int i = 0; i < legCount; i++){
            if(phase[i] == RAISED){
                continue;   // its joints don't follow the body
            }
            if(phase[i] != STANCE){
                copy3(footBody[i], candidateFoot[i]);
                // The landing point is on the floor - a height change moves it in the body frame
                Frames::bodyToLeg(legs[i], swings[i].target[0], swings[i].target[1], -candidatePose.z, point);
                if(!isReachableInLeg(i, point[0], point[1], point[2])){
                    return false;
                }
                // a tilt turns the body under the swing foot (it stays put in the level frame): the foot and the
                // swing's start (its joint space fallback, see swingPosition) must stay reachable
                if(candidateTilt.roll != poseTilt.roll || candidateTilt.pitch != poseTilt.pitch){
                    if(!isReachableInBody(i, footBody[i][0], footBody[i][1], footBody[i][2])
                            || !isReachableInBody(i, swings[i].start[0], swings[i].start[1], swings[i].start[2])){
                        return false;
                    }
                }
                // its top view segment for the clearance below (each leg's once, not twice per pair)
                const float* f = candidateFoot[i];
                if(!candidateTilt.level){
                    const Tilt& t = candidateTilt;
                    Frames::levelToBody(t.cr, t.sr, t.cp, t.sp, f[0], f[1], f[2], bodyI);
                    f = bodyI;
                }
                clearance.segmentEndOf(legs[i], f[0], f[1], f[2], candidateEnd[i]);
                continue;
            }
            const float* foot = footWorld[i];
            Frames::worldToLevel(candidatePose, foot[0], foot[1], foot[2], candidateFoot[i]);
            const float* bodyFoot = candidateFoot[i];
            if(!candidateTilt.level){
                // through the body frame - as legDistance does (the Java code does the same)
                const Tilt& t = candidateTilt;
                Frames::levelToBody(t.cr, t.sr, t.cp, t.sp, bodyFoot[0], bodyFoot[1], bodyFoot[2], bodyI);
                bodyFoot = bodyI;
            }
            Frames::bodyToLeg(legs[i], bodyFoot[0], bodyFoot[1], bodyFoot[2], point);
            if(!isReachableInRealLeg(i, point[0], point[1], point[2])){
                return infeasibleAt(i);
            }
            // its top view segment for the clearance below, from this IK (= legDistance's)
            clearance.segmentEndAt(legs[i], bodyFoot[0], bodyFoot[1], point, &angles, candidateEnd[i]);
            // the joints of a stance leg follow the body - no faster than the servos can (angles: from the IK above)
            if(config.maxJointSpeed > 0 && lastDt > 0){
                float step = config.maxJointSpeed * lastDt;
                if(fabsf(angles.coxa - jointNow[i][0]) > step || fabsf(angles.femur - jointNow[i][1]) > step
                        || fabsf(angles.tibia - jointNow[i][2]) > step){
                    return infeasibleAt(i);
                }
            }
            // the knee no straighter than minStanceKnee (angles: still from the IK above)
            if(angles.tibia < config.minStanceKnee && angles.tibia < jointNow[i][2]){
                return infeasibleAt(i);
            }
            // (after the joint checks: neutralPoint may recompute and overwrite `angles`)
            // the body waits for a leg that can't step instead of dragging it to the edge of its reach
            neutralPoint(i, point2);
            float ax = candidateFoot[i][0] - point2[0], ay = candidateFoot[i][1] - point2[1];
            float after = ax * ax + ay * ay;
            float stanceLimit = config.comfortRadius + STANCE_OFFSET_MARGIN;
            if(after > stanceLimit * stanceLimit){
                float bx = footBody[i][0] - point2[0], by = footBody[i][1] - point2[1];
                if(after > bx * bx + by * by){
                    return infeasibleAt(i);
                }
            }
        }
        for(int i = 0; i < legCount; i++){
            if(phase[i] == RAISED){
                continue;
            }
            int j = nextLeg(i);
            float after = LegClearance::distanceBetweenEnds(legs[i], candidateEnd[i], legs[j], candidateEnd[j]);
            if(after < config.legClearance && after < legDistance(i, footBody[i], j, footBody[j], poseTilt) - EPSILON){
                return false;
            }
        }
        // Lift-off decisions predict where the body goes; if the command changes mid-swing the
        // prediction is wrong - never let the body move closer to tipping over than this
        float floor = requiredMargin() / 2;
        float before = polygon.margin(pose.x, pose.y);
        float after = polygon.margin(candidatePose.x, candidatePose.y);
        return after >= floor || after >= before - EPSILON;
    }

    bool GaitPlanner::infeasibleAt(int i){
        infeasibleLeg = i;
        return false;
    }

    /** Top view distance between legs i and j, feet in the level body frame, the body tilted by t */
    float GaitPlanner::legDistance(int i, const float* a, int j, const float* b, const Tilt& t){
        return legDistance(i, a[0], a[1], a[2], j, b[0], b[1], b[2], t);
    }

    float GaitPlanner::legDistance(int i, float x, float y, float z, int j, float xj, float yj, float zj, const Tilt& t){
        if(t.level){
            return clearance.distance(legs[i], x, y, z, legs[j], xj, yj, zj);
        }
        // the legs hit each other in the body frame
        Frames::levelToBody(t.cr, t.sr, t.cp, t.sp, x, y, z, tilted);
        Frames::levelToBody(t.cr, t.sr, t.cp, t.sp, xj, yj, zj, tiltedJ);
        return clearance.distance(legs[i], tilted[0], tilted[1], tilted[2], legs[j], tiltedJ[0], tiltedJ[1], tiltedJ[2]);
    }

    /** Leg i may put its foot at (x, y, z) in the body frame: reachable and clear of both neighbours now */
    bool GaitPlanner::isFootAllowedBy(int i, float x, float y, float z, bool neighbours){
        if(neighbours){
            return isFootAllowed(i, x, y, z);
        }
        return isReachableInBody(i, x, y, z) && angles.tibia >= config.minStanceKnee;
    }

    bool GaitPlanner::isFootAllowed(int i, float x, float y, float z){
        // a foothold: where the knee would be straighter than minStanceKnee the leg would be due at once
        if(!isReachableInBody(i, x, y, z) || angles.tibia < config.minStanceKnee){
            return false;
        }
        int next = nextLeg(i);
        int previous = previousLeg(i);
        return isClearOf(i, x, y, z, next, footBody[next]) && isClearOf(i, x, y, z, previous, footBody[previous]);
    }

    int GaitPlanner::nextLeg(int i) const {
        int j = (i + 1) % legCount;
        while(phase[j] == RAISED && j != i){
            j = (j + 1) % legCount;
        }
        return j;
    }

    int GaitPlanner::previousLeg(int i) const {
        int j = (i + legCount - 1) % legCount;
        while(phase[j] == RAISED && j != i){
            j = (j + legCount - 1) % legCount;
        }
        return j;
    }

    bool GaitPlanner::isClearOf(int i, float x, float y, float z, int j, const float* footJ){
        return legDistance(i, x, y, z, j, footJ[0], footJ[1], footJ[2], reachTilt) >= config.legClearance;
    }

    // ---------------------------------------------------------------- swing

    void GaitPlanner::advanceSwings(float dt){
        float ground = -pose.z;
        for(int i = 0; i < legCount; i++){
            if(phase[i] != SWING){
                continue;
            }
            float previous = swings[i].progress;
            swings[i].progress += dt / swings[i].time;
            // A neighbour may have moved into the path (the command changed since lift-off):
            // wait in the air rather than hit it
            swingPosition(i, nextSwing);
            if(!swings[i].down && wouldGetCloser(i, nextSwing)){
                swings[i].progress = previous;
                if(++swings[i].heldTicks >= SWING_HOLD_REPLAN_TICKS){
                    replanSwing(i);
                }
                continue;
            }
            swings[i].heldTicks = 0;
            if(swings[i].progress >= 1){
                Frames::levelToWorld(pose, swings[i].target[0], swings[i].target[1], ground, footWorld[i]);
                footWorld[i][2] = 0;
                phase[i] = STANCE;
            }
        }
    }

    /**
     * The neighbour in the way is on the ground and the body won't push it closer, so waiting would
     * never end - start a new swing from where the foot is now, to a foothold clear of the neighbours
     */
    void GaitPlanner::replanSwing(int i){
        // not predicting the neighbours: they are stuck too (the body waits for this leg to land)
        if(!chooseFoothold(i, nextSwing, false)){
            putDown(i);
            return;
        }
        swings[i].down = false;
        copy3(footBody[i], swings[i].start);
        copy3(nextSwing, swings[i].target);
        swings[i].progress = 0;
        swings[i].time = swingTimeFor(i, swings[i].minTime);
        swings[i].heldTicks = 0;
    }

    bool GaitPlanner::wouldGetCloser(int i, const float* next){
        for(int k = -1; k <= 1; k += 2){
            int j = neighbour(i, k);
            float after = legDistance(i, next, j, footBody[j], poseTilt);
            if(after < config.legClearance && after < legDistance(i, footBody[i], j, footBody[j], poseTilt) - EPSILON){
                return true;
            }
        }
        return false;
    }

    /**
     * Swing foot position in the body frame, interpolated in the leg's polar coordinates (an arc around
     * the coxa never cuts through the unreachable hole next to it). Smooth start/stop, lift highest at 42 % (LIFT_SHAPE),
     * lowered where the servos don't allow the full lift; joint space fallback close to the body.
     */
    void GaitPlanner::swingPosition(int i, float* out){
        float t = GaitMath::minf(1, swings[i].progress);
        float s = t * t * (3 - 2 * t);
        const LegMount& mount = legs[i];
        float ground = -pose.z - mount.z;

        Frames::bodyToLeg(mount, swings[i].start[0], swings[i].start[1], swings[i].start[2], point);
        float startAngle = (float)GaitMath::atan2(point[1], point[0]);
        float startRadius = (float)GaitMath::sqrt(point[0] * point[0] + point[1] * point[1]);
        float startZ = point[2];
        Frames::bodyToLeg(mount, swings[i].target[0], swings[i].target[1], swings[i].target[2], point);
        float targetAngle = (float)GaitMath::atan2(point[1], point[0]);
        float targetRadius = (float)GaitMath::sqrt(point[0] * point[0] + point[1] * point[1]);

        float angle = startAngle + (targetAngle - startAngle) * s;
        float radius = startRadius + (targetRadius - startRadius) * s;
        float x = radius * (float)GaitMath::cos(angle);
        float y = radius * (float)GaitMath::sin(angle);
        float base = startZ + (ground - startZ) * s;

        float lift = swings[i].lift * LIFT_SHAPE * t * (1 - t) * (2 - t);
        if(lift > 0 && !isReachableInLeg(i, x, y, base + lift)){
            float lo = 0, hi = lift;
            for(int k = 0; k < SEARCH_ITERATIONS; k++){
                float mid = (lo + hi) / 2;
                if(isReachableInLeg(i, x, y, base + mid)){
                    lo = mid;
                }else{
                    hi = mid;
                }
            }
            lift = lo;
        }
        if(!isReachableInLeg(i, x, y, base + lift)){
            // Servo limits are a box in joint space, so interpolating joint angles always stays
            // within them - follow that path, as close to the desired point as reachable.
            desired[0] = x;
            desired[1] = y;
            desired[2] = base + lift;
            jointSpaceSwingPosition(i, s, point);
            float lo = 0, hi = 1;
            for(int k = 0; k < SEARCH_ITERATIONS; k++){
                float mid = (lo + hi) / 2;
                if(isReachableInLeg(i,
                        point[0] + (desired[0] - point[0]) * mid,
                        point[1] + (desired[1] - point[1]) * mid,
                        point[2] + (desired[2] - point[2]) * mid)){
                    lo = mid;
                }else{
                    hi = mid;
                }
            }
            x = point[0] + (desired[0] - point[0]) * lo;
            y = point[1] + (desired[1] - point[1]) * lo;
            float z = point[2] + (desired[2] - point[2]) * lo;
            Frames::legToBody(mount, x, y, z, out);
            return;
        }
        Frames::legToBody(mount, x, y, base + lift, out);
    }

    /** Foot position (level leg frame) after interpolating joint angles from the lift-off point to the landing point */
    void GaitPlanner::jointSpaceSwingPosition(int i, float s, float* out){
        const LegMount& mount = legs[i];
        Frames::bodyToLeg(mount, swings[i].start[0], swings[i].start[1], swings[i].start[2], out);
        levelLegToLeg(i, out[0], out[1], out[2], out, reachTilt);
        kinematics.inverse(out[0], out[1], out[2], startAngles);
        Frames::bodyToLeg(mount, swings[i].target[0], swings[i].target[1], -pose.z, out);
        levelLegToLeg(i, out[0], out[1], out[2], out, reachTilt);
        kinematics.inverse(out[0], out[1], out[2], targetAngles);
        angles.set(
            startAngles.coxa + (targetAngles.coxa - startAngles.coxa) * s,
            startAngles.femur + (targetAngles.femur - startAngles.femur) * s,
            startAngles.tibia + (targetAngles.tibia - startAngles.tibia) * s);
        kinematics.forward(angles, out);
        legToLevelLeg(i, out[0], out[1], out[2], out, reachTilt);
    }

    // ---------------------------------------------------------------- raised legs

    /**
     * Leg i out of the gait: direction 1 raises it from `ground` (its foot, level body frame), -1 lowers it from
     * the raised pose to `ground` (a foothold). The path: straight up / down between `ground` and raiseLift above
     * it (as high as the servos allow), the joints turning between there and the raised pose (stays within the
     * servo limits: both ends are within them).
     */
    void GaitPlanner::startRaise(int i, const float* ground, int direction){
        float x = ground[0], y = ground[1], z = -pose.z;
        float lift = config.raiseLift;
        if(!isReachableInBody(i, x, y, z + lift)){
            float lo = 0, hi = lift;
            for(int k = 0; k < SEARCH_ITERATIONS; k++){
                float mid = (lo + hi) / 2;
                if(isReachableInBody(i, x, y, z + mid)){
                    lo = mid;
                }else{
                    hi = mid;
                }
            }
            lift = lo;
        }
        raises[i].ground[0] = x;
        raises[i].ground[1] = y;
        raises[i].ground[2] = z;
        raises[i].lifted[0] = x;
        raises[i].lifted[1] = y;
        raises[i].lifted[2] = z + lift;
        Frames::bodyToLeg(legs[i], x, y, z + lift, point);
        levelLegToLeg(i, point[0], point[1], point[2], point, poseTilt);
        kinematics.inverse(point[0], point[1], point[2], angles);
        raises[i].from[0] = angles.coxa;
        raises[i].from[1] = angles.femur;
        raises[i].from[2] = angles.tibia;
        raises[i].progress = direction > 0 ? 0 : 1;
        raises[i].direction = direction;
        phase[i] = RAISED;
    }

    /** Raising / lowering legs move on; a lowered leg lands (STANCE) */
    void GaitPlanner::advanceRaised(float dt){
        for(int i = 0; i < legCount; i++){
            if(phase[i] == RAISED && raises[i].direction == 0){
                // held up: the dance's joint offsets, rate limited; back to none outside the four legs stance
                bool dancing = quad && posture == STANDING;
                for(int j = 0; j < 3; j++){
                    raises[i].offset[j] = approach(raises[i].offset[j], dancing ? raises[i].offsetWanted[j] : 0,
                                                  config.raisedOffsetSpeed * dt);
                }
            }
            if(phase[i] != RAISED || raises[i].direction == 0){
                continue;
            }
            raises[i].progress += raises[i].direction * dt / config.raiseDuration;
            if(raises[i].progress >= 1){
                raises[i].progress = 1;
                raises[i].direction = 0;
            }else if(raises[i].progress <= 0){
                raises[i].progress = 0;
                raises[i].direction = 0;
                Frames::levelToWorld(pose, raises[i].ground[0], raises[i].ground[1], raises[i].ground[2], footWorld[i]);
                footWorld[i][2] = 0;
                phase[i] = STANCE;
            }
        }
    }

    /**
     * The raised pose of leg i (planner joint angles), within its servo limits (SERVO_MARGIN inside) - with the
     * simulator's limits the same floats as the Java code's fixed SERVO_RANGE model
     */
    void GaitPlanner::raisedAngles(int i, JointAngles& out) const {
        const LegMount& mount = legs[i];
        const JointLimits& l = limits[i];
        float side = mount.x < 0 ? -1 : 1;   // turning towards the front: clockwise on the left, seen from above
        float h0 = l.half[0] - SERVO_MARGIN, h1 = l.half[1] - SERVO_MARGIN, h2 = l.half[2] - SERVO_MARGIN;
        const float* offset = raises[i].offset;
        out.set(clampf(mount.coxaCenter + side * config.raisedCoxaTurn + offset[0], l.center[0] - h0, l.center[0] + h0),
                clampf(-config.raisedFemur + offset[1], l.center[1] - h1, l.center[1] + h1),
                clampf(config.raisedTibia + offset[2], l.center[2] - h2, l.center[2] + h2));
    }

    bool GaitPlanner::hasRaisedOffset(int i) const {
        return raises[i].offset[0] != 0 || raises[i].offset[1] != 0 || raises[i].offset[2] != 0;
    }

    /**
     * Dance: the body height moves towards its base + heightBobWanted at heightBobSpeed, as far as feasible - only
     * standing still (otherwise back to the base). The neutral points stay those of the base height (no stepping).
     */
    void GaitPlanner::moveHeightBob(float dt){
        float wanted = posture == STANDING && !isMovingCommanded() ? heightBobWanted : 0;
        float step = approach(heightBob, wanted, config.heightBobSpeed * dt) - heightBob;
        float before = pose.z;
        moveHeight(step);
        heightBob += pose.z - before;
        if(fabsf(heightBob) < EPSILON && wanted == 0){
            heightBob = 0;
        }
    }

    /** RAISED leg i: its foot in its real frame (footLeg) and in the level body frame (footBody) */
    void GaitPlanner::raisedFoot(int i){
        float p = raises[i].progress;
        if(p < RAISE_LIFT_SHARE){
            float t = p / RAISE_LIFT_SHARE;
            float s = t * t * (3 - 2 * t);
            for(int k = 0; k < 3; k++){
                footBody[i][k] = raises[i].ground[k] + (raises[i].lifted[k] - raises[i].ground[k]) * s;
            }
            Frames::bodyToLeg(legs[i], footBody[i][0], footBody[i][1], footBody[i][2], footLeg[i]);
            levelLegToLeg(i, footLeg[i][0], footLeg[i][1], footLeg[i][2], footLeg[i], poseTilt);
            return;
        }
        float t = (p - RAISE_LIFT_SHARE) / (1 - RAISE_LIFT_SHARE);
        float s = t * t * (3 - 2 * t);
        raisedAngles(i, targetAngles);
        angles.set(raises[i].from[0] + (targetAngles.coxa - raises[i].from[0]) * s,
                   raises[i].from[1] + (targetAngles.femur - raises[i].from[1]) * s,
                   raises[i].from[2] + (targetAngles.tibia - raises[i].from[2]) * s);
        kinematics.forward(angles, footLeg[i]);
        legToLevelLeg(i, footLeg[i][0], footLeg[i][1], footLeg[i][2], point, poseTilt);
        Frames::legToBody(legs[i], point[0], point[1], point[2], footBody[i]);
    }

    void GaitPlanner::liftLegs(float dt){
        if(hasRaisedLegs()){
            liftLegsOnFour(dt);
            return;
        }
        int blockedByStability = -1;
        int stanceCount = 0;
        for(int i = 0; i < legCount; i++){
            considered[i] = phase[i] != STANCE;
            waiting[i] = false;
            if(phase[i] == STANCE){
                stanceCount++;
                urgency[i] = i == tiltBlockingLeg ? 0 : timeToLimit(i);
            }
        }
        // Most urgent first; at most one pass over the legs
        while(stanceCount > 3){
            int best = -1;
            for(int i = 0; i < legCount; i++){
                if(!considered[i] && (best < 0 || urgency[i] < urgency[best])){
                    best = i;
                }
            }
            if(best < 0){
                break;
            }
            considered[best] = true;
            if(urgency[best] > liftAheadFor(best)){
                continue;   // a less urgent leg with slower steps may still be due
            }
            if(hasSwingingNeighbour(best)){
                waiting[best] = true;
                continue;
            }
            // a less urgent leg must not take the turn of a waiting neighbour (fast walking: a leg is due
            // again as soon as it lands - lifting it again would keep the neighbour waiting forever)
            if(hasWaitingNeighbour(best)){
                continue;
            }
            if(!isStableWithout(best)){
                if(blockedByStability < 0){
                    blockedByStability = best;
                }
                continue;
            }
            if(lift(best)){
                stanceCount--;
            }
        }
        if(blockedByStability >= 0 && phase[blockedByStability] == STANCE){
            shiftBodyTowardsSupportWithout(blockedByStability, dt);
        }
    }

    bool GaitPlanner::hasWaitingNeighbour(int i) const {
        return waiting[nextLeg(i)] || waiting[previousLeg(i)];
    }

    /** The stability margin in force: quadStabilityMargin with legs raised, else minStabilityMargin, mm */
    float GaitPlanner::requiredMargin() const {
        return hasRaisedLegs() ? config.quadStabilityMargin : config.minStabilityMargin;
    }

    bool GaitPlanner::hasRaisedLegs() const {
        for(int i = 0; i < legCount; i++){
            if(phase[i] == RAISED){
                return true;
            }
        }
        return false;
    }

    /** Move the body towards the centre of the feet that would remain on the ground, so `lifted` can be lifted */
    void GaitPlanner::shiftBodyTowardsSupportWithout(int lifted, float dt){
        if(hasRaisedLegs()){
            swayFor(lifted, dt);
            return;
        }
        float cx = 0, cy = 0;
        int n = 0;
        for(int i = 0; i < legCount; i++){
            if(i != lifted && phase[i] == STANCE){
                cx += footWorld[i][0];
                cy += footWorld[i][1];
                n++;
            }
        }
        if(n < 3){
            return;
        }
        shiftBody(cx / n - pose.x, cy / n - pose.y, dt);
    }

    /**
     * liftLegs on four legs: the crawl - one leg in the air at a time, in a fixed order (crawlNext): a hind leg,
     * the fore leg on its side, the other hind leg, the other fore leg (hind / fore along the motion). Every lift
     * needs the body shifted first (the other three's triangle has the middle on its edge); the order makes each
     * shift short. Choosing the leg freely (urgency, slack, cost) kept swinging the body between legs or stepping
     * one leg on the spot. The body shifts for the next leg at once; once the leg is due (or the body is blocked)
     * the body waits for the shift, and the leg steps when stable.
     */
    void GaitPlanner::liftLegsOnFour(float dt){
        // the body could not follow the command (not waiting for a shift: speedScale is 0 then)
        bool blocked = !swayHold && speedScale <= BLOCKED_SCALE;
        swayHold = false;
        int next = crawlNext();
        swayLeg = next;
        for(int i = 0; i < legCount; i++){
            if(phase[i] == SWING){
                // While a leg is in the air the body does not run past the edge of the next leg's triangle (its
                // landing point counts): it would have to come back before that leg (a small step back after every
                // second step - the middle legs, ~13 mm). It stops instead.
                if(next >= 0 && swayNeed(next) > -SWAY_EXTRA && isAgainstMotion(swayX, swayY)){
                    swayHold = true;
                }
                return;
            }
        }
        if(next < 0){
            return;
        }
        bool due = blocked;
        for(int i = 0; i < legCount; i++){
            if(phase[i] == STANCE){
                urgency[i] = i == tiltBlockingLeg ? 0 : timeToLimit(i);
                due |= i == next ? urgency[i] <= liftAheadFor(i) : urgency[i] <= 0;
            }
        }
        if(!isStableWithout(next)){
            if(!swayFor(next, dt) && due){
                // the shift is not possible (a leg out of its reach that way): the next leg in the order goes first
                crawlLast = next;
            }
            // a due leg: the body waits for the shift (walking it often runs away from the triangle faster)
            swayHold = due;
        }else if(due && lift(next)){
            crawlLast = next;
        }
    }

    /**
     * The next leg of the crawl: the order hind A, fore A, hind B, fore B goes on from the last leg that stepped
     * (crawlLast). Hind / fore: the two feet behind / ahead along the body's motion (their neutral points), A / B:
     * the two sides of it. Turning in place: around the body against the turn. -1: no motion or not four legs.
     */
    int GaitPlanner::crawlNext(){
        int count = 0;
        for(int i = 0; i < legCount; i++){
            if(phase[i] != RAISED){
                if(count == 4){
                    return -1;
                }
                crawlLegs[count++] = i;
            }
        }
        if(count != 4){
            return -1;
        }
        float mx = commandVx, my = commandVy;
        float speed = (float)GaitMath::sqrt(mx * mx + my * my);
        if(speed < CRAWL_MIN_SPEED){
            if(commandYawRate == 0){
                return -1;
            }
            // turning in place: around the body (the legs' order around it), against the turn
            int last = indexIn(crawlLegs, crawlLast);
            if(last < 0){
                return crawlLegs[0];
            }
            return crawlLegs[(last + (commandYawRate > 0 ? 3 : 1)) % 4];
        }
        mx /= speed;
        my /= speed;
        // sort by the neutral point along the motion: [0], [1] hind, [2], [3] fore
        for(int k = 0; k < 4; k++){
            neutralPoint(crawlLegs[k], point2);
            crawlKey[k] = point2[0] * mx + point2[1] * my;
            crawlSide[k] = mx * point2[1] - my * point2[0];
        }
        for(int a = 1; a < 4; a++){
            for(int b = a; b > 0 && crawlKey[b] < crawlKey[b - 1]; b--){
                swapCrawl(b, b - 1);
            }
        }
        // the sequence: hind A, the fore leg on its side, hind B, the other fore leg
        bool sameSide = crawlSide[0] * crawlSide[2] > 0;
        crawlOrder[0] = crawlLegs[0];
        // walking diagonally (within 22.5 deg of 45 deg): the diagonal order - hind A, the fore leg on the other side
        bool diagonal = fabsf(2 * mx * my) > DIAGONAL_SIN;
        bool firstFore2 = sameSide != diagonal;
        crawlOrder[1] = firstFore2 ? crawlLegs[2] : crawlLegs[3];
        crawlOrder[2] = crawlLegs[1];
        crawlOrder[3] = firstFore2 ? crawlLegs[3] : crawlLegs[2];
        int last = indexIn(crawlOrder, crawlLast);
        if(last < 0){
            // start with the hind leg further behind its neutral point
            return behindNeutral(crawlOrder[0]) >= behindNeutral(crawlOrder[2]) ? crawlOrder[0] : crawlOrder[2];
        }
        return crawlOrder[(last + 1) % 4];
    }

    void GaitPlanner::swapCrawl(int a, int b){
        int leg = crawlLegs[a];
        crawlLegs[a] = crawlLegs[b];
        crawlLegs[b] = leg;
        float key = crawlKey[a];
        crawlKey[a] = crawlKey[b];
        crawlKey[b] = key;
        float side = crawlSide[a];
        crawlSide[a] = crawlSide[b];
        crawlSide[b] = side;
    }

    /** Index of `leg` in a crawl array of 4, -1 if not there */
    int GaitPlanner::indexIn(const int* order, int leg){
        for(int k = 0; k < 4; k++){
            if(order[k] == leg){
                return k;
            }
        }
        return -1;
    }

    /** Whether the direction (world frame) is against the commanded motion of the body */
    bool GaitPlanner::isAgainstMotion(float dx, float dy) const {
        float c, s;
        pose.toWorldTrig(c, s);
        return dx * (commandVx * c - commandVy * s) + dy * (commandVx * s + commandVy * c) < 0;
    }

    int GaitPlanner::getCrawlNext() const {
        return hasRaisedLegs() && swayLeg >= 0 && phase[swayLeg] != RAISED ? swayLeg : -1;
    }

    /** How far behind its neutral point the foot of stance leg i is along the foot's motion, mm */
    float GaitPlanner::behindNeutral(int i){
        neutralPoint(i, point2);
        float ux = footVelocityX(point2[0], point2[1]);
        float uy = footVelocityY(point2[0], point2[1]);
        float speed = (float)GaitMath::sqrt(ux * ux + uy * uy);
        return speed < EPSILON ? 0 : ((footBody[i][0] - point2[0]) * ux + (footBody[i][1] - point2[1]) * uy) / speed;
    }

    /**
     * On four legs: how far the body must shift before leg `lifted` can be lifted (<= 0: none) - the centre of
     * mass, now and where the command takes it by the end of a swing (isStableWithout checks there too),
     * SWAY_EXTRA more than the stability margin inside the other three's triangle. swayX / swayY: the direction
     * (world frame), away from the triangle's edge closest to it.
     */
    float GaitPlanner::swayNeed(int lifted){
        polygon.clear();
        for(int i = 0; i < legCount; i++){
            if(i != lifted && phase[i] == STANCE){
                polygon.add(footWorld[i][0], footWorld[i][1]);
            }else if(i != lifted && phase[i] == SWING){
                // where it lands
                Frames::levelToWorld(pose, swings[i].target[0], swings[i].target[1], 0, point2);
                polygon.add(point2[0], point2[1]);
            }
        }
        polygon.build();
        int hull = polygon.getHullSize();
        if(hull < 3){
            return INFINITY;
        }
        float c, s;
        pose.toWorldTrig(c, s);
        float qx = pose.x + (commandVx * c - commandVy * s) * config.swingDuration;
        float qy = pose.y + (commandVx * s + commandVy * c) * config.swingDuration;
        float worst = INFINITY;
        for(int e = 0; e < hull; e++){
            float ax = polygon.getHullX(e), ay = polygon.getHullY(e);
            float ex = polygon.getHullX((e + 1) % hull) - ax, ey = polygon.getHullY((e + 1) % hull) - ay;
            float length = (float)GaitMath::sqrt(ex * ex + ey * ey);
            if(length == 0){
                continue;
            }
            // counter-clockwise hull: inside on the left, the inward normal (-ey, ex)
            float distance = GaitMath::minf((ex * (pose.y - ay) - ey * (pose.x - ax)) / length,
                                            (ex * (qy - ay) - ey * (qx - ax)) / length);
            if(distance < worst){
                worst = distance;
                swayX = -ey / length;
                swayY = ex / length;
            }
        }
        return requiredMargin() + SWAY_EXTRA - worst;
    }

    /**
     * On four legs: shift the body as little as it takes to lift leg `lifted` (swayNeed) - towards the middle of
     * the triangle it was ~45 mm, and every shift costs the legs reach (walking stalled)
     */
    bool GaitPlanner::swayFor(int lifted, float dt){
        float need = swayNeed(lifted);
        if(need > 0 && need < INFINITY){
            return shiftBody(swayX * need, swayY * need, dt);
        }
        return true;
    }

    /**
     * Move the body by (dx, dy) (world frame) at BODY_SHIFT_SPEED (on four legs quadShiftSpeed), as far as
     * feasible. @return false if it could not move at all
     */
    bool GaitPlanner::shiftBody(float dx, float dy, float dt){
        float distance = (float)GaitMath::sqrt(dx * dx + dy * dy);
        if(distance < EPSILON){
            return true;
        }
        float step = GaitMath::minf(distance, (hasRaisedLegs() ? config.quadShiftSpeed : BODY_SHIFT_SPEED) * dt);
        dx *= step / distance;
        dy *= step / distance;
        currentStabilityMargin();   // support polygon for isFeasible
        float lo = 0, hi = 1;
        candidate.set(pose.x + dx, pose.y + dy, pose.z, pose.yaw, pose.roll, pose.pitch);
        if(!isFeasible(candidate)){
            for(int k = 0; k < SEARCH_ITERATIONS; k++){
                float mid = (lo + hi) / 2;
                candidate.set(pose.x + dx * mid, pose.y + dy * mid, pose.z, pose.yaw, pose.roll, pose.pitch);
                if(isFeasible(candidate)){
                    lo = mid;
                }else{
                    hi = mid;
                }
            }
        }else{
            lo = 1;
        }
        pose.x += dx * lo;
        pose.y += dy * lo;
        // in the level body frame
        float c, s;
        pose.toWorldTrig(c, s);
        bodyShiftX += (dx * c + dy * s) * lo;
        bodyShiftY += (-dx * s + dy * c) * lo;
        return lo > 0;
    }

    bool GaitPlanner::hasSwingingNeighbour(int i) const {
        return phase[nextLeg(i)] == SWING || phase[previousLeg(i)] == SWING;
    }

    void GaitPlanner::rememberLiftOffset(int i){
        neutralPoint(i, point2);
        float ux = footVelocityX(point2[0], point2[1]);
        float uy = footVelocityY(point2[0], point2[1]);
        float speed = (float)GaitMath::sqrt(ux * ux + uy * uy);
        swings[i].liftBehind = speed < EPSILON ? 0
                : ((footBody[i][0] - point2[0]) * ux + (footBody[i][1] - point2[1]) * uy) / speed;
    }

    bool GaitPlanner::lift(int i){
        rememberLiftOffset(i);
        // the body waits (blocked): the neighbours won't move as the command says - don't predict them
        if(!chooseFoothold(i, swings[i].target, speedScale > BLOCKED_SCALE)){
            return false;
        }
        startSwing(i, config.swingDuration, config.stepHeight);
        swings[i].lastWalkTime = swings[i].time;
        return true;
    }

    /** Leg i into the air towards swings[i].target */
    /**
     * No clear foothold for a held swing: the foot goes straight down where it is - seen from above it does
     * not move, so it gets no closer to the neighbour. Otherwise the leg could hang in the air for good.
     */
    void GaitPlanner::putDown(int i){
        if(!isReachableInBody(i, footBody[i][0], footBody[i][1], -pose.z)){
            return;
        }
        copy3(footBody[i], swings[i].start);
        swings[i].target[0] = footBody[i][0];
        swings[i].target[1] = footBody[i][1];
        swings[i].target[2] = -pose.z;
        swings[i].lift = 0;
        swings[i].progress = 0;
        swings[i].time = swingTimeFor(i, swings[i].minTime);
        swings[i].heldTicks = 0;
        swings[i].down = true;
    }

    void GaitPlanner::startSwing(int i, float duration, float height){
        swings[i].down = false;
        copy3(footBody[i], swings[i].start);
        swings[i].progress = 0;
        swings[i].lift = height;
        swings[i].minTime = duration;
        swings[i].time = swingTimeFor(i, duration);
        swings[i].heldTicks = 0;
        phase[i] = SWING;
    }

    /**
     * How long the swing of leg i must take so that no joint turns faster than maxJointSpeed, at least
     * minTime: the joint moves of the whole step and of the lift alone, times the peak / average speed of
     * their profiles (lift fastest right after lift-off, the move in the middle) - 3 IK calls
     */
    float GaitPlanner::swingTimeFor(int i, float minTime){
        return stepTimeFor(i, swings[i].start, swings[i].target, swings[i].lift, minTime);
    }

    /**
     * How long a step of leg i from `from` (body frame) to `to` (on the floor: its z is not used) lifted `lift` must take so that
     * no joint turns faster than maxJointSpeed, at least minTime - see swingTimeFor
     */
    float GaitPlanner::stepTimeFor(int i, const float* from, const float* to, float lift, float minTime){
        if(config.maxJointSpeed <= 0){
            return minTime;
        }
        const LegMount& mount = legs[i];
        Frames::bodyToLeg(mount, from[0], from[1], from[2], point);
        levelLegToLeg(i, point[0], point[1], point[2], point2, reachTilt);
        if(!kinematics.inverse(point2[0], point2[1], point2[2], fromAngles)){
            return minTime;
        }
        float needed = 0;
        Frames::bodyToLeg(mount, to[0], to[1], -pose.z, point2);
        levelLegToLeg(i, point2[0], point2[1], point2[2], point2, reachTilt);
        if(kinematics.inverse(point2[0], point2[1], point2[2], toAngles)){
            needed = SWING_MOVE_PEAK * largestJointChange(fromAngles, toAngles);
        }
        if(lift > 0){
            levelLegToLeg(i, point[0], point[1], point[2] + lift, point2, reachTilt);
            if(kinematics.inverse(point2[0], point2[1], point2[2], toAngles)){
                needed = GaitMath::maxf(needed, SWING_LIFT_PEAK * largestJointChange(fromAngles, toAngles));
            }
        }
        return GaitMath::maxf(minTime, needed / config.maxJointSpeed);
    }

    float GaitPlanner::largestJointChange(const JointAngles& a, const JointAngles& b){
        return GaitMath::maxf(fabsf(b.coxa - a.coxa), GaitMath::maxf(fabsf(b.femur - a.femur), fabsf(b.tibia - a.tibia)));
    }

    float GaitPlanner::liftAheadFor(int i) const {
        return (hasRaisedLegs() ? config.quadLiftAheadTime : config.liftAheadTime) * GaitMath::maxf(1, swings[i].lastWalkTime / config.swingDuration);
    }

    /**
     * Standing still: feet away from their neutral points step back there, the furthest first, under
     * the same rules as walking (no neighbour in the air, the rest keeps the centre of mass inside the
     * support polygon, foothold clear of the neighbours). The body does not move.
     */
    void GaitPlanner::settleLegs(){
        if(hasRaisedLegs() || posture == RAISING_LEGS){
            settleShifting();
            return;
        }
        int stanceCount = 0;
        for(int i = 0; i < legCount; i++){
            considered[i] = phase[i] != STANCE;
            if(phase[i] == STANCE){
                stanceCount++;
            }
        }
        while(stanceCount > 3){
            int best = -1;
            float bestOffset = heightSpeed != 0 ? config.movingSettleTolerance : config.settleTolerance;
            for(int i = 0; i < legCount; i++){
                if(!considered[i]){
                    float offset = i == tiltBlockingLeg ? INFINITY : neutralOffset(i);
                    if(offset > bestOffset){
                        best = i;
                        bestOffset = offset;
                    }
                }
            }
            if(best < 0){
                break;
            }
            considered[best] = true;
            if(hasSwingingNeighbour(best) || !isStableWithout(best)){
                continue;
            }
            neutralPoint(best, nextSwing);
            if(!isFootholdClear(best, nextSwing)){
                continue;
            }
            copy3(nextSwing, swings[best].target);
            startSwing(best, settleDuration(), GaitMath::maxf(config.settleStepHeight, config.stepHeight - SETTLE_STEP_LOWER));
            stanceCount--;
        }
    }

    /**
     * settleLegs on four legs (and on six into the quadruped stance): lifting a leg may need the body shifted
     * towards the others first. The feet are judged against their neutral points moved by those shifts
     * (bodyShift: the body is that far from where it was, so the feet belong that much the other way) - one leg
     * at a time, the body shifting before it when needed. When every foot is in place, the body moves back -
     * then each foot is at its neutral point.
     */
    void GaitPlanner::settleShifting(){
        int count = 0;
        for(int i = 0; i < legCount; i++){
            if(phase[i] == RAISED){
                continue;
            }
            if(phase[i] != STANCE){
                return;     // one leg in the air at a time
            }
            count++;
        }
        if(count < 4){
            return;
        }
        int best = -1;
        float bestOffset = heightSpeed != 0 ? config.movingSettleTolerance : config.settleTolerance;
        for(int i = 0; i < legCount; i++){
            if(phase[i] != STANCE){
                continue;
            }
            neutralPoint(i, point2);
            float offset = i == tiltBlockingLeg ? FLT_MAX
                    : (float)GaitMath::hypot(footBody[i][0] - point2[0] + bodyShiftX, footBody[i][1] - point2[1] + bodyShiftY);
            if(offset > bestOffset){
                best = i;
                bestOffset = offset;
            }
        }
        if(best < 0){
            // the feet in place: the body back (world frame)
            float c, s;
            pose.toWorldTrig(c, s);
            shiftBody(-bodyShiftX * c + bodyShiftY * s, -bodyShiftX * s - bodyShiftY * c, lastDt);
            return;
        }
        if(!isStableWithout(best)){
            shiftBodyTowardsSupportWithout(best, lastDt);
            return;
        }
        neutralPoint(best, nextSwing);
        nextSwing[0] -= bodyShiftX;
        nextSwing[1] -= bodyShiftY;
        if(!isFootholdClear(best, nextSwing)){
            return;
        }
        copy3(nextSwing, swings[best].target);
        startSwing(best, settleDuration(), GaitMath::maxf(config.settleStepHeight, config.stepHeight - SETTLE_STEP_LOWER));
    }

    /** Horizontal distance of leg i's foot from its neutral point (body frame), mm */
    float GaitPlanner::neutralOffset(int i){
        neutralPoint(i, point2);
        float dx = footBody[i][0] - point2[0];
        float dy = footBody[i][1] - point2[1];
        return (float)GaitMath::sqrt(dx * dx + dy * dy);
    }

    /**
     * New foothold (body frame): from the neutral point, against the direction the foot will travel
     * during stance, most of the way to the edge of reach - so the next stance is as long as possible.
     */
    bool GaitPlanner::chooseFoothold(int i, float* out, bool predict){
        neutralPoint(i, point2);
        float ux = footVelocityX(point2[0], point2[1]);
        float uy = footVelocityY(point2[0], point2[1]);
        float speed = (float)GaitMath::sqrt(ux * ux + uy * uy);
        if(speed < EPSILON){
            copy3(point2, out);
            return true;
        }
        float dx = -ux / speed, dy = -uy / speed;
        // as far ahead as the foot was behind at lift-off (stroke centring), within the limits
        float offset = GaitMath::maxf(config.maxStepOffset, GaitMath::minf(swings[i].liftBehind, config.maxCenteredStepOffset));
        float reach = GaitMath::minf(reachAlongRay(i, point2[0], point2[1], point2[2], dx, dy),
                                     offset / config.footholdFraction);
        // Shorter and shorter steps until the foothold is clear of the neighbours
        for(float fraction = config.footholdFraction; fraction >= 0 && reach >= 0; fraction -= 0.2f){
            out[0] = point2[0] + dx * reach * GaitMath::maxf(0, fraction);
            out[1] = point2[1] + dy * reach * GaitMath::maxf(0, fraction);
            out[2] = point2[2];
            if(isFootholdClear(i, out, predict)){
                return true;
            }
        }
        return false;
    }

    /**
     * Foothold must be allowed now, clear of where the neighbours will be when it lands, and the
     * middle of the swing must be clear of the neighbours now
     */
    bool GaitPlanner::isFootholdClear(int i, const float* target, bool predict){
        if(!isFootAllowed(i, target[0], target[1], target[2])){
            return false;
        }
        // middle of the swing - an arc around the coxa, see swingPosition
        const LegMount& mount = legs[i];
        Frames::bodyToLeg(mount, footBody[i][0], footBody[i][1], footBody[i][2], point);
        float a0 = (float)GaitMath::atan2(point[1], point[0]);
        float r0 = (float)GaitMath::sqrt(point[0] * point[0] + point[1] * point[1]);
        float z0 = point[2];
        Frames::bodyToLeg(mount, target[0], target[1], target[2], point);
        float a1 = (float)GaitMath::atan2(point[1], point[0]);
        float r1 = (float)GaitMath::sqrt(point[0] * point[0] + point[1] * point[1]);
        float am = (a0 + a1) / 2, rm = (r0 + r1) / 2;
        Frames::legToBody(mount, rm * (float)GaitMath::cos(am), rm * (float)GaitMath::sin(am), (z0 + point[2]) / 2, point);
        float mx = point[0], my = point[1], mz = point[2];
        for(int k = -1; k <= 1; k += 2){
            int j = neighbour(i, k);
            if(!isClearOf(i, mx, my, mz, j, footBody[j])){
                return false;
            }
            if(!predict){
                continue;
            }
            const float* f = footBody[j];
            point[0] = f[0] + footVelocityX(f[0], f[1]) * config.swingDuration;
            point[1] = f[1] + footVelocityY(f[0], f[1]) * config.swingDuration;
            point[2] = f[2];
            if(legDistance(i, target[0], target[1], target[2], j, point[0], point[1], point[2], reachTilt) < config.legClearance){
                return false;
            }
        }
        return true;
    }

    /**
     * How long until stance leg i runs out of room at the commanded velocity, s: out of reach, or too
     * close to a neighbour. Simulates the body moving ahead.
     * Any time beyond liftAheadTime means the same to liftLegs (not lifted now) - INFINITY is returned
     * as soon as that is certain, the rest of the look-ahead would only cost time.
     */
    float GaitPlanner::timeToLimit(int i){
        if(!isLegFeasibleAt(i, pose)){
            return 0;
        }
        float liftAhead = liftAheadFor(i);
        float horizon = GaitMath::maxf(URGENCY_HORIZON, liftAhead + URGENCY_STEP);
        float lo = 0, hi = -1;
        for(float t = URGENCY_STEP; t <= horizon + EPSILON; t += URGENCY_STEP){
            if(!isLegFeasibleAt(i, stepPose(t, 1))){
                hi = t;
                break;
            }
            lo = t;
            if(lo > liftAhead){
                return INFINITY;   // the result would be >= lo
            }
        }
        if(hi < 0){
            return INFINITY;
        }
        for(int k = 0; k < URGENCY_SEARCH_ITERATIONS; k++){
            float mid = (lo + hi) / 2;
            if(isLegFeasibleAt(i, stepPose(mid, 1))){
                lo = mid;
            }else{
                hi = mid;
            }
        }
        return lo;
    }

    /** Stance leg i within its comfort radius, reachable and clear of both neighbours with the body at `at` */
    bool GaitPlanner::isLegFeasibleAt(int i, const BodyPose& at){
        footAt(i, at, footI);
        neutralPoint(i, point2);
        float ox = footI[0] - point2[0], oy = footI[1] - point2[1];
        if(ox * ox + oy * oy > config.comfortRadius * config.comfortRadius){
            return false;
        }
        if(!reachTilt.level){
            // the feet in the body frame once; leg i's segment from the IK of the reach check (= the Java code)
            const Tilt& t = reachTilt;
            Frames::levelToBody(t.cr, t.sr, t.cp, t.sp, footI[0], footI[1], footI[2], bodyI);
            Frames::bodyToLeg(legs[i], bodyI[0], bodyI[1], bodyI[2], point);
            if(!isReachableInRealLeg(i, point[0], point[1], point[2]) || angles.tibia < config.minStanceKnee){
                return false;
            }
            clearance.segmentEndAt(legs[i], bodyI[0], bodyI[1], point, &angles, segmentEndI);
            for(int k = -1; k <= 1; k += 2){
                int j = neighbour(i, k);
                footAt(j, at, footNeighbour);
                Frames::levelToBody(t.cr, t.sr, t.cp, t.sp, footNeighbour[0], footNeighbour[1], footNeighbour[2], footNeighbour);
                if(clearance.distanceFromEnd(legs[i], segmentEndI, legs[j], footNeighbour[0], footNeighbour[1], footNeighbour[2]) < config.legClearance){
                    return false;
                }
            }
            return true;
        }
        Frames::bodyToLeg(legs[i], footI[0], footI[1], footI[2], point);
        if(!isReachableInLeg(i, point[0], point[1], point[2]) || angles.tibia < config.minStanceKnee){
            return false;
        }
        // leg i's top view segment from the IK just done (= legDistance(i, footI, ...), one IK instead of three)
        clearance.segmentEndAt(legs[i], footI[0], footI[1], point, &angles, segmentEndI);
        for(int k = -1; k <= 1; k += 2){
            int j = neighbour(i, k);
            footAt(j, at, footNeighbour);
            if(clearance.distanceFromEnd(legs[i], segmentEndI, legs[j], footNeighbour[0], footNeighbour[1], footNeighbour[2]) < config.legClearance){
                return false;
            }
        }
        return true;
    }

    /** Foot position in the level body frame with the body at the given pose (swing feet move with the body) */
    void GaitPlanner::footAt(int i, const BodyPose& at, float* out){
        if(phase[i] == STANCE){
            Frames::worldToLevel(at, footWorld[i][0], footWorld[i][1], footWorld[i][2], out);
        }else{
            copy3(footBody[i], out);
        }
    }

    /**
     * Speed governor: the share (0..1] of the command the legs can keep up with - the body goes slower
     * smoothly instead of stopping and going (speedScale). Per leg: its stance lasts stroke / foot speed, at
     * least governorK swings (it may wait for a neighbour's swing first); stroke = landing point ahead of the
     * neutral point + room behind it, along the foot's motion. The foot speeds grow with the command, so the
     * limit is found once per command direction (vx, vy, yaw x GOVERNOR_YAW_RADIUS) and body height, and
     * reused while they stay (recomputed at most every GOVERNOR_PERIOD ticks - ~200 IK calls).
     */
    float GaitPlanner::governor(float vx, float vy, float yawRate){
        float yaw = yawRate * GOVERNOR_YAW_RADIUS;
        float norm = (float)GaitMath::sqrt(vx * vx + vy * vy + yaw * yaw);
        if(config.governorK <= 0 || norm < EPSILON){
            return 1;
        }
        float dx = vx / norm, dy = vy / norm, dz = yaw / norm;
        bool same = !isnan(governorCachedLimit) && dx * governorDir[0] + dy * governorDir[1] + dz * governorDir[2] > GOVERNOR_SAME_DIRECTION
                && fabsf(pose.z - governorHeight) < GOVERNOR_SAME_HEIGHT && config.stepHeight == governorStepHeight
                && fabsf(pose.roll - governorRoll) < SAME_TILT && fabsf(pose.pitch - governorPitch) < SAME_TILT;
        if(!same && governorLeg < 0 && (isnan(governorCachedLimit) || ++governorTicks >= GOVERNOR_PERIOD)){
            // a new limit, one leg per tick (all at once took ~10 ms on the ESP32: ticks over 20 ms)
            governorTicks = 0;
            governorLeg = 0;
            governorPartial = INFINITY;
            governorNext[0] = dx;
            governorNext[1] = dy;
            governorNext[2] = dz;
            governorNextHeight = pose.z;
            governorNextRoll = pose.roll;
            governorNextPitch = pose.pitch;
        }
        if(governorLeg >= 0){
            if(phase[governorLeg] != RAISED){
                governorPartial = GaitMath::minf(governorPartial, governorLegLimit(governorLeg, governorNext[0], governorNext[1],
                                                                                   governorNext[2] / GOVERNOR_YAW_RADIUS));
            }
            if(++governorLeg >= legCount){
                governorLeg = -1;
                copy3(governorNext, governorDir);
                governorHeight = governorNextHeight;
                governorRoll = governorNextRoll;
                governorPitch = governorNextPitch;
                governorStepHeight = config.stepHeight;
                governorCachedLimit = governorPartial;
            }
        }
        // until the first limit is found: none (the body is still accelerating then)
        return !isnan(governorCachedLimit) && norm > governorCachedLimit ? governorCachedLimit / norm : 1;
    }

    /** Largest command (governor norm units) along the unit command (vx, vy, yawRate) leg i keeps up with */
    float GaitPlanner::governorLegLimit(int i, float vx, float vy, float yawRate){
        float maxAhead = config.maxCenteredStepOffset > config.maxStepOffset ? config.maxCenteredStepOffset : config.maxStepOffset;
        neutralPoint(i, governorFrom);
        float ux = -(vx - yawRate * governorFrom[1]);
        float uy = -(vy + yawRate * governorFrom[0]);
        float speed = (float)GaitMath::sqrt(ux * ux + uy * uy);
        if(speed < EPSILON){
            return INFINITY;
        }
        float tx = ux / speed, ty = uy / speed;
        float x = governorFrom[0], y = governorFrom[1], z = governorFrom[2];
        float behind = GaitMath::minf(reachAlongRay(i, x, y, z, tx, ty, false), config.comfortRadius);
        float ahead = GaitMath::minf(reachAlongRay(i, x, y, z, -tx, -ty, false) * config.footholdFraction, maxAhead);
        if(behind < 0 || ahead < 0){
            return INFINITY;
        }
        governorTo[0] = x - tx * ahead;
        governorTo[1] = y - ty * ahead;
        governorFrom[0] = x + tx * behind;
        governorFrom[1] = y + ty * behind;
        float swing = stepTimeFor(i, governorFrom, governorTo, config.stepHeight, config.swingDuration);
        return (ahead + behind) / ((hasRaisedLegs() ? config.quadGovernorK : config.governorK) * swing * speed);
    }

    /** Velocity of a stance foot at (x, y) in the body frame: opposite to the body's own motion there (each component needs one coordinate) */
    float GaitPlanner::footVelocityX(float x, float y) const {
        return -(commandVx - commandYawRate * y);
    }

    float GaitPlanner::footVelocityY(float x, float y) const {
        return -(commandVy + commandYawRate * x);
    }

    /**
     * Distance along a horizontal ray (body frame) from an allowed point to the edge of leg i's reach
     * or to a collision with a neighbour. -1 if the start point itself is not allowed.
     */
    float GaitPlanner::reachAlongRay(int i, float x, float y, float z, float dx, float dy){
        return reachAlongRay(i, x, y, z, dx, dy, true);
    }

    /** @param neighbours also stop at a neighbour's foot (where it is now); false: the reach alone */
    float GaitPlanner::reachAlongRay(int i, float x, float y, float z, float dx, float dy, bool neighbours){
        if(!isFootAllowedBy(i, x, y, z, neighbours)){
            return -1;
        }
        if(isFootAllowedBy(i, x + dx * RAY_LENGTH, y + dy * RAY_LENGTH, z, neighbours)){
            return RAY_LENGTH;
        }
        float lo = 0, hi = RAY_LENGTH;
        for(int k = 0; k < SEARCH_ITERATIONS; k++){
            float mid = (lo + hi) / 2;
            if(isFootAllowedBy(i, x + dx * mid, y + dy * mid, z, neighbours)){
                lo = mid;
            }else{
                hi = mid;
            }
        }
        return lo;
    }

    bool GaitPlanner::isReachableInBody(int i, float x, float y, float z){
        Frames::bodyToLeg(legs[i], x, y, z, point);
        return isReachableInLeg(i, point[0], point[1], point[2]);
    }

    /**
     * Foot (level leg frame: Frames::bodyToLeg of a level body frame point; the leg's real frame with reachTilt)
     * within the servo limits, at least minFootRadius from the coxa axis and with the knee
     * bent by SERVO_MARGIN at least: a straight leg is the edge of the geometry, not of a servo (the robot's
     * tibia servo goes past it) - a stance foot stopped exactly there and rounding made the next IK fail
     */
    bool GaitPlanner::isReachableInLeg(int i, float x, float y, float z){
        if(!reachTilt.level){
            levelLegToLeg(i, x, y, z, tilted, reachTilt);
            return isReachableInRealLeg(i, tilted[0], tilted[1], tilted[2]);
        }
        return isReachableInRealLeg(i, x, y, z);
    }

    /** isReachableInLeg in the leg's real frame */
    bool GaitPlanner::isReachableInRealLeg(int i, float x, float y, float z){
        return x * x + y * y >= config.minFootRadius * config.minFootRadius
            && kinematics.isReachable(limits[i], x, y, z, angles, SERVO_MARGIN)
            && angles.tibia > SERVO_MARGIN;
    }

    /**
     * Level leg frame (Frames::bodyToLeg of a level body frame point) -> leg i's real frame with the body tilted
     * by t; out may be the input
     */
    void GaitPlanner::levelLegToLeg(int i, float x, float y, float z, float* out, const Tilt& t){
        if(t.level){
            out[0] = x;
            out[1] = y;
            out[2] = z;
            return;
        }
        Frames::legToBody(legs[i], x, y, z, out);
        Frames::levelToBody(t.cr, t.sr, t.cp, t.sp, out[0], out[1], out[2], out);
        Frames::bodyToLeg(legs[i], out[0], out[1], out[2], out);
    }

    /** The inverse of levelLegToLeg */
    void GaitPlanner::legToLevelLeg(int i, float x, float y, float z, float* out, const Tilt& t){
        if(t.level){
            out[0] = x;
            out[1] = y;
            out[2] = z;
            return;
        }
        Frames::legToBody(legs[i], x, y, z, out);
        Frames::bodyToLevel(t.cr, t.sr, t.cp, t.sp, out[0], out[1], out[2], out);
        Frames::bodyToLeg(legs[i], out[0], out[1], out[2], out);
    }

    /** Neutral foot point of leg i on the ground (level body frame), cached per body height and tilt */
    void GaitPlanner::neutralPoint(int i, float* out){
        // walking: for the current height, recomputed when it changes by 0.5 mm;
        // posture transitions: for a given height, coxa direction blend and reach position
        bool followHeight = isnan(neutralSpecHeight);
        bool stale = followHeight
            ? !isnan(neutralCachedSpec) || fabsf(neutralHeight - (pose.z - heightBob)) > 0.5f
            : neutralCachedSpec != neutralSpecHeight;
        stale = stale || neutralCachedTransition != neutralTransition
            || (neutralTransition && !(neutralCachedFrom == neutralSpecFrom));
        // the tilt moves the floor closer to some legs, further from others (NaN: never computed)
        stale = stale || !(fabsf(neutralRoll - pose.roll) < SAME_TILT && fabsf(neutralPitch - pose.pitch) < SAME_TILT);
        stale = stale || neutralCachedQuad != quadNeutral;
        if(stale || isnan(neutralHeight) || neutralCachedBlend != neutralBlend){
            // the dance's height bob does not move them (the feet would step to its beat)
            float height = followHeight ? pose.z - heightBob : neutralSpecHeight;
            // on failure (Java: exception) keep the old points, don't retry before the spec changes again
            neutralError = !updateNeutralPoints(height, poseTilt);
            neutralHeight = height;
            neutralRoll = pose.roll;
            neutralPitch = pose.pitch;
            neutralCachedSpec = neutralSpecHeight;
            neutralCachedBlend = neutralBlend;
            neutralCachedTransition = neutralTransition;
            neutralCachedFrom = neutralSpecFrom;
            neutralCachedQuad = quadNeutral;
        }
        out[0] = neutral[i][0];
        out[1] = neutral[i][1];
        out[2] = -pose.z;
    }

    /** All neutral points for that body height - none is changed unless all can be computed */
    bool GaitPlanner::updateNeutralPoints(float bodyHeight, const Tilt& tilt){
        float computed[MAX_LEGS][3];
        // for that tilt, also when called for a candidate pose (isFeasible)
        Tilt saved = reachTilt;
        reachTilt = tilt;
        bool found = true;
        for(int k = 0; found && k < legCount; k++){
            found = computeNeutralPoint(k, bodyHeight, computed[k]);
        }
        if(found && quadNeutral){
            centreQuadrupedNeutral(bodyHeight, computed);
        }
        reachTilt = saved;
        if(!found){
            return false;
        }
        for(int k = 0; k < legCount; k++){
            copy3(computed[k], neutral[k]);
        }
        neutralHeight = bodyHeight;
        neutralRoll = tilt.roll;
        neutralPitch = tilt.pitch;
        neutralCachedSpec = neutralSpecHeight;
        neutralCachedBlend = neutralBlend;
        neutralCachedTransition = neutralTransition;
        neutralCachedFrom = neutralSpecFrom;
        neutralCachedQuad = quadNeutral;
        return true;
    }

    /**
     * Quadruped neutral points: the four legs' points move together so that their centre is under the centre of
     * mass (the body origin) - as far as all stay reachable. Lifting any of the four then needs the same, small
     * body shift (their triangles' long edges cross the middle). The raised legs keep their own points (put down
     * there).
     */
    void GaitPlanner::centreQuadrupedNeutral(float bodyHeight, float (*points)[3]){
        float cx = 0, cy = 0;
        int n = 0;
        for(int k = 0; k < legCount; k++){
            if((raiseMask & (1 << k)) == 0){
                cx += points[k][0];
                cy += points[k][1];
                n++;
            }
        }
        cx /= n;
        cy /= n;
        float lo = 0, hi = 1;
        if(isQuadrupedShiftReachable(bodyHeight, points, cx, cy)){
            lo = 1;
        }else{
            for(int k = 0; k < SEARCH_ITERATIONS; k++){
                float mid = (lo + hi) / 2;
                if(isQuadrupedShiftReachable(bodyHeight, points, cx * mid, cy * mid)){
                    lo = mid;
                }else{
                    hi = mid;
                }
            }
        }
        for(int k = 0; k < legCount; k++){
            if((raiseMask & (1 << k)) == 0){
                points[k][0] -= cx * lo;
                points[k][1] -= cy * lo;
            }
        }
    }

    bool GaitPlanner::isQuadrupedShiftReachable(float bodyHeight, float (*points)[3], float dx, float dy){
        for(int k = 0; k < legCount; k++){
            if((raiseMask & (1 << k)) == 0
                    && !(isReachableInBody(k, points[k][0] - dx, points[k][1] - dy, -bodyHeight) && angles.tibia >= config.minStanceKnee)){
                return false;
            }
        }
        return true;
    }

    /**
     * Neutral point of leg i (body frame, on the ground) for the body height, in the coxa direction
     * neutralBlend (0 = straight out sideways, 1 = coxa centre): the middle of the reach; for a loaded
     * transition stage the middle of the reach common to both stage heights, at most TRANSITION_RADIUS out
     */
    bool GaitPlanner::computeNeutralPoint(int i, float bodyHeight, float* out){
        const LegMount& mount = legs[i];
        float z = -bodyHeight;
        float heading = neutralBlend * mount.coxaCenter;
        if(quadNeutral && (raiseMask & (1 << i)) == 0){
            // towards the front: clockwise on the left, seen from above
            heading += (mount.x < 0 ? -1 : 1) * (mount.y < 0 ? config.quadRearTurn : config.quadMiddleTurn);
        }
        float c = (float)GaitMath::cos(heading);
        float s = (float)GaitMath::sin(heading);
        float first, last;
        if(!reachRange(i, bodyHeight, c, s, first, last)){
            // tilted, the floor along this ray may be out of the leg's reach: the level body's point
            Tilt saved = reachTilt;
            reachTilt = levelTilt;
            bool found = reachRange(i, bodyHeight, c, s, first, last);
            reachTilt = saved;
            if(!found){
                return false;
            }
        }
        float d = (first + last) / 2;
        if(neutralTransition){
            float first2, last2;
            if(!isnan(neutralSpecFrom) && reachRange(i, neutralSpecFrom, c, s, first2, last2)
                    && GaitMath::maxf(first, first2) <= GaitMath::minf(last, last2)){
                first = GaitMath::maxf(first, first2);
                last = GaitMath::minf(last, last2);
            }
            d = (first + last) / 2;
            float closer = GaitMath::maxf(first + TRANSITION_MARGIN, TRANSITION_RADIUS);
            d = GaitMath::minf(d, GaitMath::minf(closer, last));
            // standing up: straight to the walking neutral point of the final height if it is fine for this
            // stage too - then no correcting step at the end
            float walkFirst, walkLast;
            if(posture == STANDING_UP && reachRange(i, standHeight, c, s, walkFirst, walkLast)){
                float walking = (walkFirst + walkLast) / 2;
                if(walking >= first + TRANSITION_MARGIN && walking <= last - TRANSITION_MARGIN){
                    d = walking;
                }
            }
        }
        Frames::legToBody(mount, d * c, d * s, z, out);
        return true;
    }

    /**
     * First and last reachable distance along (c, s) in leg i's frame at that body height, on a 0.5 mm grid
     * (multiples of 0.5 are exact floats). The reach along a ray is one interval (minFootRadius cuts off the
     * inner part that appears high up; checked for every height and both limit sets), so its edges are
     * searched instead of scanning every sample: from a reachable sample - the middle of this leg's previous
     * range first (the edges move little between calls), then a coarse scan, then every sample - outwards in
     * growing steps, then bisection. Same result as a full scan, ~20 IK calls instead of ~200.
     */
    bool GaitPlanner::reachRange(int i, float bodyHeight, float c, float s, float& first, float& last){
        float z = -bodyHeight;
        const int samples = (int)(RobotGeometry::MAX_LEG_LENGTH / 0.5f) + 1;
        first = -1;
        last = -1;
        int inside = -1;
        int hint = reachHint[i];
        if(hint >= 0 && hint < samples && isReachableAtSample(i, hint, c, s, z)){
            inside = hint;
        }
        for(int k = 0; inside < 0 && k < samples; k += REACH_COARSE_STEP){
            if(isReachableAtSample(i, k, c, s, z)){
                inside = k;
            }
        }
        for(int k = 0; inside < 0 && k < samples; k++){
            if(isReachableAtSample(i, k, c, s, z)){
                inside = k;
            }
        }
        if(inside < 0){
            return false;
        }
        int lowest = reachEdge(i, inside, -1, samples, c, s, z);
        int highest = reachEdge(i, inside, 1, samples, c, s, z);
        reachHint[i] = (lowest + highest) / 2;
        first = lowest * 0.5f;
        last = highest * 0.5f;
        return true;
    }

    /** The last reachable sample from the reachable sample `inside` in `direction` (-1 / 1) */
    int GaitPlanner::reachEdge(int i, int inside, int direction, int samples, float c, float s, float z){
        // reachable at `in`, not at `out` (or out of the grid)
        int in = inside, out = inside;
        for(int step = 1; ; step *= 2){
            out = in + direction * step;
            if(out < 0 || out >= samples){
                out = direction < 0 ? -1 : samples;
                break;
            }
            if(!isReachableAtSample(i, out, c, s, z)){
                break;
            }
            in = out;
        }
        while(out - in > 1 || in - out > 1){
            int mid = (in + out) / 2;
            if(isReachableAtSample(i, mid, c, s, z)){
                in = mid;
            }else{
                out = mid;
            }
        }
        return in;
    }

    bool GaitPlanner::isReachableAtSample(int i, int k, float c, float s, float z){
        float d = k * 0.5f;
        return isReachableInLeg(i, d * c, d * s, z);
    }

    float GaitPlanner::maxStepHeight(){
        float result = MAX_STEP_SEARCH;
        for(int i = 0; i < legCount; i++){
            if(phase[i] == RAISED){
                continue;
            }
            neutralPoint(i, point2);
            Frames::bodyToLeg(legs[i], point2[0], point2[1], point2[2], footI);
            if(isReachableInLeg(i, footI[0], footI[1], footI[2] + result)){
                continue;
            }
            float lo = 0, hi = result;
            for(int k = 0; k < SEARCH_ITERATIONS; k++){
                float mid = (lo + hi) / 2;
                if(isReachableInLeg(i, footI[0], footI[1], footI[2] + mid)){
                    lo = mid;
                }else{
                    hi = mid;
                }
            }
            result = lo;
        }
        return result;
    }

    // ---------------------------------------------------------------- stability

    bool GaitPlanner::isStableWithout(int lifted){
        polygon.clear();
        for(int i = 0; i < legCount; i++){
            if(i != lifted && phase[i] == STANCE){
                polygon.add(footWorld[i][0], footWorld[i][1]);
            }
        }
        polygon.build();
        if(polygon.margin(pose.x, pose.y) < requiredMargin()){
            return false;
        }
        // Where the centre of mass will be when the leg lands
        float c, s;
        pose.toWorldTrig(c, s);
        float dx = commandVx * config.swingDuration;
        float dy = commandVy * config.swingDuration;
        return polygon.margin(pose.x + dx * c - dy * s, pose.y + dx * s + dy * c) >= requiredMargin();
    }

    float GaitPlanner::currentStabilityMargin(){
        polygon.clear();
        for(int i = 0; i < legCount; i++){
            if(phase[i] == STANCE){
                polygon.add(footWorld[i][0], footWorld[i][1]);
            }
        }
        polygon.build();
        return polygon.margin(pose.x, pose.y);
    }

    // ---------------------------------------------------------------- output

    void GaitPlanner::updateFeet(){
        for(int i = 0; i < legCount; i++){
            if(phase[i] == RAISED){
                raisedFoot(i);
            }else{
                if(phase[i] == STANCE){
                    const float* foot = footWorld[i];
                    Frames::worldToLevel(pose, foot[0], foot[1], foot[2], footBody[i]);
                }else{
                    swingPosition(i, footBody[i]);
                }
                Frames::bodyToLeg(legs[i], footBody[i][0], footBody[i][1], footBody[i][2], footLeg[i]);
                levelLegToLeg(i, footLeg[i][0], footLeg[i][1], footLeg[i][2], footLeg[i], poseTilt);
            }
            if(kinematics.inverse(footLeg[i][0], footLeg[i][1], footLeg[i][2], angles)){
                jointNow[i][0] = angles.coxa;
                jointNow[i][1] = angles.femur;
                jointNow[i][2] = angles.tibia;
            }
        }
    }
}
