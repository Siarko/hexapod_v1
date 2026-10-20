#include "gaitPlanner.h"
#include "frames.h"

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
    /** Bisection steps of timeToLimit: 3 ms is plenty to order the legs (12 made the slowest ticks on the ESP32) */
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
            swingProgress[i] = 0;
            swingLift[i] = 0;
            swingTime[i] = swingDuration;
            swingHeldTicks[i] = 0;
            reachHint[i] = -1;
            swingMinTime[i] = swingDuration;
            walkSwingTime[i] = 0;
            liftBehind[i] = 0;
            swingDown[i] = false;
            jointNow[i][0] = jointNow[i][1] = jointNow[i][2] = 0;
            for(int k = 0; k < 3; k++){
                footWorld[i][k] = footBody[i][k] = footLeg[i][k] = 0;
                swingStart[i][k] = swingTarget[i][k] = neutral[i][k] = 0;
            }
        }
    }

    bool GaitPlanner::reset(float bodyHeight){
        posture = STANDING;
        neutralSpecHeight = NAN;
        neutralBlend = 1;
        neutralTransition = false;
        heightSpeed = 0;
        // same cache rule as neutralPoint(), but a failure is reported here
        if((fabsf(neutralHeight - bodyHeight) > 0.5f || isnan(neutralHeight) || !isnan(neutralCachedSpec)
                || neutralCachedBlend != neutralBlend || neutralCachedTransition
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
            liftBehind[i] = 0;
        }
        commandVx = commandVy = commandYawRate = 0;
        idleTime = 0;
        speedScale = 1;
        updateFeet();
        stabilityMargin = currentStabilityMargin();
        return true;
    }

    bool GaitPlanner::resetResting(){
        if(!reset(restHeight - restFootLift)){
            return false;
        }
        posture = RESTING;
        setRestNeutral();
        if(!updateNeutralPoints(neutralSpecHeight, poseTilt)){
            reset(restHeight - restFootLift);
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
        standHeight = GaitMath::minf(bodyHeight, maxBodyHeight);
        if(posture == RESTING || posture == LYING_DOWN){
            posture = STANDING_UP;
            setStep(0);
        }
    }

    void GaitPlanner::lieDown(){
        if(posture == STANDING || posture == STANDING_UP){
            posture = LYING_DOWN;
            setStep(0);
        }
    }

    void GaitPlanner::tick(float dt, float vx, float vy, float vz, float yawRate){
        lastDt = dt;
        bool standing = posture == STANDING;
        // the tilt first (user 2026-10-20: it has priority), walking takes the reach left; the posture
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
        heightSpeed = approach(heightSpeed, standing ? vz : postureSpeed(), maxHeightAcceleration * dt);

        heightLimited = false;
        if(heightSpeed != 0){
            moveHeight(dt * heightSpeed);
        }
        moveBody(dt);
        advanceSwings(dt);
        if(isMovingCommanded()){
            idleTime = 0;
            liftLegs(dt);
        }else{
            idleTime += dt;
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
            // body slides along the edge of its reach towards the target (a step towards a target beyond it used
            // to find nothing feasible and the body stuck, user 2026-10-19)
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

    void GaitPlanner::setBodyTilt(float roll, float pitch){
        float angle = (float)GaitMath::sqrt(roll * roll + pitch * pitch);
        if(angle > maxTilt){
            roll *= maxTilt / angle;
            pitch *= maxTilt / angle;
        }
        tiltRoll = roll;
        tiltPitch = pitch;
    }

    void GaitPlanner::accelerate(float dt, float vx, float vy, float yawRate){
        float dx = vx - commandVx, dy = vy - commandVy;
        float change = (float)GaitMath::sqrt(dx * dx + dy * dy);
        float limit = maxAcceleration * dt;
        if(change <= limit){
            commandVx = vx;
            commandVy = vy;
        }else{
            commandVx += dx * limit / change;
            commandVy += dy * limit / change;
        }
        commandYawRate = approach(commandYawRate, yawRate, maxYawAcceleration * dt);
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
        float speed = GaitMath::minf(postureHeightSpeed, (float)GaitMath::sqrt(2 * maxHeightAcceleration * fabsf(distance)));
        return distance > 0 ? speed : -speed;
    }

    /** NaN: the current step does not move the body */
    float GaitPlanner::postureTargetHeight() const {
        switch(posture){
            case LYING_DOWN:
                return postureStep == 2 ? stageHeight() : postureStep == 3 ? restHeight - restFootLift : NAN;
            case STANDING_UP:
                return postureStep == 2 ? stageHeight() : NAN;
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
                // shuffle (standing tilted they stay put as before 2026-10-20)
                return idleTime > settleDelay && tiltRoll == 0 && tiltPitch == 0;
            case LYING_DOWN:
                return postureStep == 1 || postureStep == 4;
            case STANDING_UP:
                return postureStep == 1 || postureStep == 3;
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
            if(phase[i] != STANCE){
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
        neutralSpecHeight = restHeight;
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
                    startStages(pose.z, restHeight);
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
                }else if(postureStep == 3 && isAtHeight(restHeight - restFootLift)){
                    setRestNeutral();
                    setStep(4);
                }else if(postureStep == 4 && (areFeetSettled() || isSteppingStuck())){
                    posture = RESTING;
                }
                break;
            case STANDING_UP:
                if(postureStep == 0 && heightSpeed == 0 && pose.isLevel()){
                    startStages(GaitMath::maxf(pose.z, restHeight), standHeight);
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
            default:
                break;
        }
    }

    bool GaitPlanner::isAtHeight(float height) const {
        return fabsf(pose.z - height) < HEIGHT_TOLERANCE && heightSpeed == 0;
    }

    /** Every foot on the ground at its neutral point */
    bool GaitPlanner::areFeetSettled(){
        for(int i = 0; i < legCount; i++){
            if(phase[i] != STANCE || neutralOffset(i) > settleTolerance){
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
        if(dz > 0 && pose.z + dz > maxBodyHeight){
            dz = GaitMath::maxf(0, maxBodyHeight - pose.z);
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
            if(phase[i] != STANCE){
                copy3(footBody[i], candidateFoot[i]);
                // The landing point is on the floor - a height change moves it in the body frame
                Frames::bodyToLeg(legs[i], swingTarget[i][0], swingTarget[i][1], -candidatePose.z, point);
                if(!isReachableInLeg(i, point[0], point[1], point[2])){
                    return false;
                }
                // a tilt turns the body under the swing foot (it stays put in the level frame): the foot and the
                // swing's start (its joint space fallback, see swingPosition) must stay reachable
                if(candidateTilt.roll != poseTilt.roll || candidateTilt.pitch != poseTilt.pitch){
                    if(!isReachableInBody(i, footBody[i][0], footBody[i][1], footBody[i][2])
                            || !isReachableInBody(i, swingStart[i][0], swingStart[i][1], swingStart[i][2])){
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
            if(maxJointSpeed > 0 && lastDt > 0){
                float step = maxJointSpeed * lastDt;
                if(fabsf(angles.coxa - jointNow[i][0]) > step || fabsf(angles.femur - jointNow[i][1]) > step
                        || fabsf(angles.tibia - jointNow[i][2]) > step){
                    return infeasibleAt(i);
                }
            }
            // the knee no straighter than minStanceKnee (angles: still from the IK above)
            if(angles.tibia < minStanceKnee && angles.tibia < jointNow[i][2]){
                return infeasibleAt(i);
            }
            // (after the joint checks: neutralPoint may recompute and overwrite `angles`)
            // the body waits for a leg that can't step instead of dragging it to the edge of its reach
            neutralPoint(i, point2);
            float ax = candidateFoot[i][0] - point2[0], ay = candidateFoot[i][1] - point2[1];
            float after = ax * ax + ay * ay;
            float stanceLimit = comfortRadius + STANCE_OFFSET_MARGIN;
            if(after > stanceLimit * stanceLimit){
                float bx = footBody[i][0] - point2[0], by = footBody[i][1] - point2[1];
                if(after > bx * bx + by * by){
                    return infeasibleAt(i);
                }
            }
        }
        for(int i = 0; i < legCount; i++){
            int j = (i + 1) % legCount;
            float after = LegClearance::distanceBetweenEnds(legs[i], candidateEnd[i], legs[j], candidateEnd[j]);
            if(after < legClearance && after < legDistance(i, footBody[i], j, footBody[j], poseTilt) - EPSILON){
                return false;
            }
        }
        // Lift-off decisions predict where the body goes; if the command changes mid-swing the
        // prediction is wrong - never let the body move closer to tipping over than this
        float floor = minStabilityMargin / 2;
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
        return isReachableInBody(i, x, y, z) && angles.tibia >= minStanceKnee;
    }

    bool GaitPlanner::isFootAllowed(int i, float x, float y, float z){
        // a foothold: where the knee would be straighter than minStanceKnee the leg would be due at once
        if(!isReachableInBody(i, x, y, z) || angles.tibia < minStanceKnee){
            return false;
        }
        int next = (i + 1) % legCount;
        int previous = (i + legCount - 1) % legCount;
        return isClearOf(i, x, y, z, next, footBody[next]) && isClearOf(i, x, y, z, previous, footBody[previous]);
    }

    bool GaitPlanner::isClearOf(int i, float x, float y, float z, int j, const float* footJ){
        return legDistance(i, x, y, z, j, footJ[0], footJ[1], footJ[2], reachTilt) >= legClearance;
    }

    // ---------------------------------------------------------------- swing

    void GaitPlanner::advanceSwings(float dt){
        float ground = -pose.z;
        for(int i = 0; i < legCount; i++){
            if(phase[i] != SWING){
                continue;
            }
            float previous = swingProgress[i];
            swingProgress[i] += dt / swingTime[i];
            // A neighbour may have moved into the path (the command changed since lift-off):
            // wait in the air rather than hit it
            swingPosition(i, nextSwing);
            if(!swingDown[i] && wouldGetCloser(i, nextSwing)){
                swingProgress[i] = previous;
                if(++swingHeldTicks[i] >= SWING_HOLD_REPLAN_TICKS){
                    replanSwing(i);
                }
                continue;
            }
            swingHeldTicks[i] = 0;
            if(swingProgress[i] >= 1){
                Frames::levelToWorld(pose, swingTarget[i][0], swingTarget[i][1], ground, footWorld[i]);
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
        swingDown[i] = false;
        copy3(footBody[i], swingStart[i]);
        copy3(nextSwing, swingTarget[i]);
        swingProgress[i] = 0;
        swingTime[i] = swingTimeFor(i, swingMinTime[i]);
        swingHeldTicks[i] = 0;
    }

    bool GaitPlanner::wouldGetCloser(int i, const float* next){
        for(int k = -1; k <= 1; k += 2){
            int j = (i + k + legCount) % legCount;
            float after = legDistance(i, next, j, footBody[j], poseTilt);
            if(after < legClearance && after < legDistance(i, footBody[i], j, footBody[j], poseTilt) - EPSILON){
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
        float t = GaitMath::minf(1, swingProgress[i]);
        float s = t * t * (3 - 2 * t);
        const LegMount& mount = legs[i];
        float ground = -pose.z - mount.z;

        Frames::bodyToLeg(mount, swingStart[i][0], swingStart[i][1], swingStart[i][2], point);
        float startAngle = (float)GaitMath::atan2(point[1], point[0]);
        float startRadius = (float)GaitMath::sqrt(point[0] * point[0] + point[1] * point[1]);
        float startZ = point[2];
        Frames::bodyToLeg(mount, swingTarget[i][0], swingTarget[i][1], swingTarget[i][2], point);
        float targetAngle = (float)GaitMath::atan2(point[1], point[0]);
        float targetRadius = (float)GaitMath::sqrt(point[0] * point[0] + point[1] * point[1]);

        float angle = startAngle + (targetAngle - startAngle) * s;
        float radius = startRadius + (targetRadius - startRadius) * s;
        float x = radius * (float)GaitMath::cos(angle);
        float y = radius * (float)GaitMath::sin(angle);
        float base = startZ + (ground - startZ) * s;

        float lift = swingLift[i] * LIFT_SHAPE * t * (1 - t) * (2 - t);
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
        Frames::bodyToLeg(mount, swingStart[i][0], swingStart[i][1], swingStart[i][2], out);
        levelLegToLeg(i, out[0], out[1], out[2], out, reachTilt);
        kinematics.inverse(out[0], out[1], out[2], startAngles);
        Frames::bodyToLeg(mount, swingTarget[i][0], swingTarget[i][1], -pose.z, out);
        levelLegToLeg(i, out[0], out[1], out[2], out, reachTilt);
        kinematics.inverse(out[0], out[1], out[2], targetAngles);
        angles.set(
            startAngles.coxa + (targetAngles.coxa - startAngles.coxa) * s,
            startAngles.femur + (targetAngles.femur - startAngles.femur) * s,
            startAngles.tibia + (targetAngles.tibia - startAngles.tibia) * s);
        kinematics.forward(angles, out);
        legToLevelLeg(i, out[0], out[1], out[2], out, reachTilt);
    }

    void GaitPlanner::liftLegs(float dt){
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
        return waiting[(i + 1) % legCount] || waiting[(i + legCount - 1) % legCount];
    }

    /** Move the body towards the centre of the feet that would remain on the ground, so `lifted` can be lifted */
    void GaitPlanner::shiftBodyTowardsSupportWithout(int lifted, float dt){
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
        float dx = cx / n - pose.x;
        float dy = cy / n - pose.y;
        float distance = (float)GaitMath::sqrt(dx * dx + dy * dy);
        if(distance < EPSILON){
            return;
        }
        float step = GaitMath::minf(distance, BODY_SHIFT_SPEED * dt);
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
    }

    bool GaitPlanner::hasSwingingNeighbour(int i) const {
        return phase[(i + 1) % legCount] == SWING || phase[(i + legCount - 1) % legCount] == SWING;
    }

    void GaitPlanner::rememberLiftOffset(int i){
        neutralPoint(i, point2);
        float ux = footVelocityX(point2[0], point2[1]);
        float uy = footVelocityY(point2[0], point2[1]);
        float speed = (float)GaitMath::sqrt(ux * ux + uy * uy);
        liftBehind[i] = speed < EPSILON ? 0
                : ((footBody[i][0] - point2[0]) * ux + (footBody[i][1] - point2[1]) * uy) / speed;
    }

    bool GaitPlanner::lift(int i){
        rememberLiftOffset(i);
        // the body waits (blocked): the neighbours won't move as the command says - don't predict them
        if(!chooseFoothold(i, swingTarget[i], speedScale > BLOCKED_SCALE)){
            return false;
        }
        startSwing(i, swingDuration, stepHeight);
        walkSwingTime[i] = swingTime[i];
        return true;
    }

    /** Leg i into the air towards swingTarget[i] */
    /**
     * No clear foothold for a held swing: the foot goes straight down where it is - seen from above it does
     * not move, so it gets no closer to the neighbour. Otherwise the leg could hang in the air for good.
     */
    void GaitPlanner::putDown(int i){
        if(!isReachableInBody(i, footBody[i][0], footBody[i][1], -pose.z)){
            return;
        }
        copy3(footBody[i], swingStart[i]);
        swingTarget[i][0] = footBody[i][0];
        swingTarget[i][1] = footBody[i][1];
        swingTarget[i][2] = -pose.z;
        swingLift[i] = 0;
        swingProgress[i] = 0;
        swingTime[i] = swingTimeFor(i, swingMinTime[i]);
        swingHeldTicks[i] = 0;
        swingDown[i] = true;
    }

    void GaitPlanner::startSwing(int i, float duration, float height){
        swingDown[i] = false;
        copy3(footBody[i], swingStart[i]);
        swingProgress[i] = 0;
        swingLift[i] = height;
        swingMinTime[i] = duration;
        swingTime[i] = swingTimeFor(i, duration);
        swingHeldTicks[i] = 0;
        phase[i] = SWING;
    }

    /**
     * How long the swing of leg i must take so that no joint turns faster than maxJointSpeed, at least
     * minTime: the joint moves of the whole step and of the lift alone, times the peak / average speed of
     * their profiles (lift fastest right after lift-off, the move in the middle) - 3 IK calls
     */
    float GaitPlanner::swingTimeFor(int i, float minTime){
        return stepTimeFor(i, swingStart[i], swingTarget[i], swingLift[i], minTime);
    }

    /**
     * How long a step of leg i from `from` (body frame) to `to` (on the floor) lifted `lift` must take so that
     * no joint turns faster than maxJointSpeed, at least minTime - see swingTimeFor
     */
    float GaitPlanner::stepTimeFor(int i, const float* from, const float* to, float lift, float minTime){
        if(maxJointSpeed <= 0){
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
        return GaitMath::maxf(minTime, needed / maxJointSpeed);
    }

    float GaitPlanner::largestJointChange(const JointAngles& a, const JointAngles& b){
        return GaitMath::maxf(fabsf(b.coxa - a.coxa), GaitMath::maxf(fabsf(b.femur - a.femur), fabsf(b.tibia - a.tibia)));
    }

    float GaitPlanner::liftAheadFor(int i) const {
        return liftAheadTime * GaitMath::maxf(1, walkSwingTime[i] / swingDuration);
    }

    /**
     * Standing still: feet away from their neutral points step back there, the furthest first, under
     * the same rules as walking (no neighbour in the air, the rest keeps the centre of mass inside the
     * support polygon, foothold clear of the neighbours). The body does not move.
     */
    void GaitPlanner::settleLegs(){
        int stanceCount = 0;
        for(int i = 0; i < legCount; i++){
            considered[i] = phase[i] != STANCE;
            if(phase[i] == STANCE){
                stanceCount++;
            }
        }
        while(stanceCount > 3){
            int best = -1;
            float bestOffset = heightSpeed != 0 ? movingSettleTolerance : settleTolerance;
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
            copy3(nextSwing, swingTarget[best]);
            startSwing(best, settleSwingDuration, GaitMath::maxf(settleStepHeight, stepHeight - SETTLE_STEP_LOWER));
            stanceCount--;
        }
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
        float offset = GaitMath::maxf(maxStepOffset, GaitMath::minf(liftBehind[i], maxCenteredStepOffset));
        float reach = GaitMath::minf(reachAlongRay(i, point2[0], point2[1], point2[2], dx, dy),
                                     offset / footholdFraction);
        // Shorter and shorter steps until the foothold is clear of the neighbours
        for(float fraction = footholdFraction; fraction >= 0 && reach >= 0; fraction -= 0.2f){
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
            int j = (i + k + legCount) % legCount;
            if(!isClearOf(i, mx, my, mz, j, footBody[j])){
                return false;
            }
            if(!predict){
                continue;
            }
            const float* f = footBody[j];
            point[0] = f[0] + footVelocityX(f[0], f[1]) * swingDuration;
            point[1] = f[1] + footVelocityY(f[0], f[1]) * swingDuration;
            point[2] = f[2];
            if(legDistance(i, target[0], target[1], target[2], j, point[0], point[1], point[2], reachTilt) < legClearance){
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
        if(ox * ox + oy * oy > comfortRadius * comfortRadius){
            return false;
        }
        if(!reachTilt.level){
            // the feet in the body frame once; leg i's segment from the IK of the reach check (= the Java code)
            const Tilt& t = reachTilt;
            Frames::levelToBody(t.cr, t.sr, t.cp, t.sp, footI[0], footI[1], footI[2], bodyI);
            Frames::bodyToLeg(legs[i], bodyI[0], bodyI[1], bodyI[2], point);
            if(!isReachableInRealLeg(i, point[0], point[1], point[2]) || angles.tibia < minStanceKnee){
                return false;
            }
            clearance.segmentEndAt(legs[i], bodyI[0], bodyI[1], point, &angles, segmentEndI);
            for(int k = -1; k <= 1; k += 2){
                int j = (i + k + legCount) % legCount;
                footAt(j, at, footNeighbour);
                Frames::levelToBody(t.cr, t.sr, t.cp, t.sp, footNeighbour[0], footNeighbour[1], footNeighbour[2], footNeighbour);
                if(clearance.distanceFromEnd(legs[i], segmentEndI, legs[j], footNeighbour[0], footNeighbour[1], footNeighbour[2]) < legClearance){
                    return false;
                }
            }
            return true;
        }
        Frames::bodyToLeg(legs[i], footI[0], footI[1], footI[2], point);
        if(!isReachableInLeg(i, point[0], point[1], point[2]) || angles.tibia < minStanceKnee){
            return false;
        }
        // leg i's top view segment from the IK just done (= legDistance(i, footI, ...), one IK instead of three)
        clearance.segmentEndAt(legs[i], footI[0], footI[1], point, &angles, segmentEndI);
        for(int k = -1; k <= 1; k += 2){
            int j = (i + k + legCount) % legCount;
            footAt(j, at, footNeighbour);
            if(clearance.distanceFromEnd(legs[i], segmentEndI, legs[j], footNeighbour[0], footNeighbour[1], footNeighbour[2]) < legClearance){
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
        if(governorK <= 0 || norm < EPSILON){
            return 1;
        }
        float dx = vx / norm, dy = vy / norm, dz = yaw / norm;
        bool same = !isnan(governorCachedLimit) && dx * governorDir[0] + dy * governorDir[1] + dz * governorDir[2] > GOVERNOR_SAME_DIRECTION
                && fabsf(pose.z - governorHeight) < GOVERNOR_SAME_HEIGHT && stepHeight == governorStepHeight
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
            governorPartial = GaitMath::minf(governorPartial, governorLegLimit(governorLeg, governorNext[0], governorNext[1],
                                                                               governorNext[2] / GOVERNOR_YAW_RADIUS));
            if(++governorLeg >= legCount){
                governorLeg = -1;
                copy3(governorNext, governorDir);
                governorHeight = governorNextHeight;
                governorRoll = governorNextRoll;
                governorPitch = governorNextPitch;
                governorStepHeight = stepHeight;
                governorCachedLimit = governorPartial;
            }
        }
        // until the first limit is found: none (the body is still accelerating then)
        return !isnan(governorCachedLimit) && norm > governorCachedLimit ? governorCachedLimit / norm : 1;
    }

    /** Largest command (governor norm units) along the unit command (vx, vy, yawRate) leg i keeps up with */
    float GaitPlanner::governorLegLimit(int i, float vx, float vy, float yawRate){
        float maxAhead = maxCenteredStepOffset > maxStepOffset ? maxCenteredStepOffset : maxStepOffset;
        neutralPoint(i, governorFrom);
        float ux = -(vx - yawRate * governorFrom[1]);
        float uy = -(vy + yawRate * governorFrom[0]);
        float speed = (float)GaitMath::sqrt(ux * ux + uy * uy);
        if(speed < EPSILON){
            return INFINITY;
        }
        float tx = ux / speed, ty = uy / speed;
        float x = governorFrom[0], y = governorFrom[1], z = governorFrom[2];
        float behind = GaitMath::minf(reachAlongRay(i, x, y, z, tx, ty, false), comfortRadius);
        float ahead = GaitMath::minf(reachAlongRay(i, x, y, z, -tx, -ty, false) * footholdFraction, maxAhead);
        if(behind < 0 || ahead < 0){
            return INFINITY;
        }
        governorTo[0] = x - tx * ahead;
        governorTo[1] = y - ty * ahead;
        governorFrom[0] = x + tx * behind;
        governorFrom[1] = y + ty * behind;
        float swing = stepTimeFor(i, governorFrom, governorTo, stepHeight, swingDuration);
        return (ahead + behind) / (governorK * swing * speed);
    }

    /** Velocity of a stance foot in the body frame: opposite to the body's own motion at that point */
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
        return x * x + y * y >= minFootRadius * minFootRadius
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
            ? !isnan(neutralCachedSpec) || fabsf(neutralHeight - pose.z) > 0.5f
            : neutralCachedSpec != neutralSpecHeight;
        stale = stale || neutralCachedTransition != neutralTransition
            || (neutralTransition && !(neutralCachedFrom == neutralSpecFrom));
        // the tilt moves the floor closer to some legs, further from others (NaN: never computed)
        stale = stale || !(fabsf(neutralRoll - pose.roll) < SAME_TILT && fabsf(neutralPitch - pose.pitch) < SAME_TILT);
        if(stale || isnan(neutralHeight) || neutralCachedBlend != neutralBlend){
            float height = followHeight ? pose.z : neutralSpecHeight;
            // on failure (Java: exception) keep the old points, don't retry before the spec changes again
            neutralError = !updateNeutralPoints(height, poseTilt);
            neutralHeight = height;
            neutralRoll = pose.roll;
            neutralPitch = pose.pitch;
            neutralCachedSpec = neutralSpecHeight;
            neutralCachedBlend = neutralBlend;
            neutralCachedTransition = neutralTransition;
            neutralCachedFrom = neutralSpecFrom;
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
        if(polygon.margin(pose.x, pose.y) < minStabilityMargin){
            return false;
        }
        // Where the centre of mass will be when the leg lands
        float c, s;
        pose.toWorldTrig(c, s);
        float dx = commandVx * swingDuration;
        float dy = commandVy * swingDuration;
        return polygon.margin(pose.x + dx * c - dy * s, pose.y + dx * s + dy * c) >= minStabilityMargin;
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
            if(phase[i] == STANCE){
                const float* foot = footWorld[i];
                Frames::worldToLevel(pose, foot[0], foot[1], foot[2], footBody[i]);
            }else{
                swingPosition(i, footBody[i]);
            }
            Frames::bodyToLeg(legs[i], footBody[i][0], footBody[i][1], footBody[i][2], footLeg[i]);
            levelLegToLeg(i, footLeg[i][0], footLeg[i][1], footLeg[i][2], footLeg[i], poseTilt);
            if(kinematics.inverse(footLeg[i][0], footLeg[i][1], footLeg[i][2], angles)){
                jointNow[i][0] = angles.coxa;
                jointNow[i][1] = angles.femur;
                jointNow[i][2] = angles.tibia;
            }
        }
    }
}
