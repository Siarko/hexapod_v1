#include "postureMachine.h"
#include "gaitProfile.h"
#include "gaitPlanner.h"

namespace Gait {

    /** A posture transition counts as at its target height within this, mm */
    static const float HEIGHT_TOLERANCE = 0.05f;
    /**
     * Height change per posture transition stage (one step of every foot each), mm, and stage count limits:
     * 20 -> 50 mm is two stages - feet in and up half way, then the walking footholds and up the rest
     */
    static const float STAGE_HEIGHT = 20;
    static const int MIN_STAGES = 2;
    static const int MAX_STAGES = 4;
    /** A posture stepping step that makes no progress for this long goes on anyway, s */
    static const float STEP_TIMEOUT = 3;

    void PostureMachine::reset(){
        posture = GaitPlanner::STANDING;
        quadWanted = quad = lieDownPending = false;
    }

    void PostureMachine::resting(){
        posture = GaitPlanner::RESTING;
        setRestNeutral();
    }

    void PostureMachine::standUp(float bodyHeight){
        if(isnan(bodyHeight)){
            return;
        }
        lieDownPending = false;
        standHeight = GaitMath::clampf(bodyHeight, config.restHeight, config.maxBodyHeight);
        if(posture == GaitPlanner::RESTING || posture == GaitPlanner::LYING_DOWN){
            posture = GaitPlanner::STANDING_UP;
            setStep(Step::PLAN);
        }
    }

    void PostureMachine::lieDown(){
        if(quad || posture == GaitPlanner::RAISING_LEGS || posture == GaitPlanner::LOWERING_LEGS){
            quadWanted = false;
            lieDownPending = true;
            return;
        }
        if(posture == GaitPlanner::STANDING || posture == GaitPlanner::STANDING_UP){
            startLyingDown();
        }
    }

    void PostureMachine::startLyingDown(){
        posture = GaitPlanner::LYING_DOWN;
        setStep(Step::PLAN);
    }

    void PostureMachine::setQuadruped(bool on){
        quadWanted = on;
        if(on){
            lieDownPending = false;
        }
    }

    /** Height speed a posture transition wants: towards its target, slowing down to arrive (v = sqrt(2 a d)) */
    float PostureMachine::speed(){
        float target = targetHeight();
        if(isnan(target)){
            return 0;
        }
        float distance = target - planner.pose.z;
        if(fabsf(distance) < HEIGHT_TOLERANCE){
            return 0;
        }
        float speed = GaitMath::minf(config.postureHeightSpeed, (float)GaitMath::sqrt(2 * config.postureHeightAcceleration * fabsf(distance)));
        return distance > 0 ? speed : -speed;
    }

    /** NaN: the current step does not move the body */
    float PostureMachine::targetHeight() const {
        switch(posture){
            case GaitPlanner::LYING_DOWN:
                return step == Step::STAGE_MOVE ? stageHeight() : step == Step::LOWER_ONTO_BELLY ? config.restHeight - config.restFootLift : NAN;
            case GaitPlanner::STANDING_UP:
                return step == Step::STAGE_MOVE ? stageHeight() : NAN;
            case GaitPlanner::RAISING_LEGS:
                return step == Step::TO_QUAD_HEIGHT ? quadEntry : NAN;
            default:
                return NAN;
        }
    }

    /** Standing still: after settleDelay. Posture transitions: in their stepping steps */
    bool PostureMachine::shouldSettle() const {
        if(planner.tiltBlockingLeg >= 0){
            return true;
        }
        switch(posture){
            case GaitPlanner::STANDING:
                // not while the stick tilts the body: the neutral points move with the tilt, the feet would
                // shuffle (standing tilted they stay put)
                return planner.idleTime > config.settleDelay && planner.tiltRoll == 0 && planner.tiltPitch == 0;
            case GaitPlanner::LYING_DOWN:
                return step == Step::STAGE_STEP || step == Step::FEET_TO_REST;
            case GaitPlanner::STANDING_UP:
                return step == Step::STAGE_STEP || step == Step::FEET_TO_WALKING;
            case GaitPlanner::RAISING_LEGS:
                return step == Step::FEET_TO_QUAD;
            case GaitPlanner::LOWERING_LEGS:
                return step == Step::FEET_TO_SIX;
            default:
                return false;
        }
    }

    void PostureMachine::setStep(Step next){
        step = next;
        stepTime = 0;
    }

    /**
     * A stepping step that can't finish (a foothold blocked by a neighbour already in place) must not keep
     * the robot stepping forever: after STEP_TIMEOUT with no leg in the air the transition goes on
     */
    bool PostureMachine::isSteppingStuck() const {
        if(stepTime < STEP_TIMEOUT){
            return false;
        }
        for(int i = 0; i < planner.legCount; i++){
            if(planner.phase[i] == GaitPlanner::SWING || planner.raised.isMoving(i)){
                return false;
            }
        }
        return true;
    }

    /** Walking neutral points for the current height */
    void PostureMachine::setWalkingNeutral(){
        planner.neutral.walking();
    }

    /** The rest points: straight out sideways, middle of the reach at restHeight - only ever reached unloaded */
    void PostureMachine::setRestNeutral(){
        planner.neutral.rest(config.restHeight);
    }

    /** Plan the stages from fromHeight to toHeight */
    void PostureMachine::startStages(float fromHeight, float toHeight){
        stageStartHeight = fromHeight;
        stageEndHeight = toHeight;
        stageCount = (int)ceil(fabsf(toHeight - fromHeight) / STAGE_HEIGHT);
        stageCount = stageCount < MIN_STAGES ? MIN_STAGES : stageCount > MAX_STAGES ? MAX_STAGES : stageCount;
        stage = 1;
        applyStage();
    }

    float PostureMachine::stageHeight() const {
        return stageStartHeight + (stageEndHeight - stageStartHeight) * stage / stageCount;
    }

    /** Neutral points of the current stage (the body is where it starts): walking direction, reachable over the stage */
    void PostureMachine::applyStage(){
        planner.neutral.stage(stageHeight(), planner.pose.z);
    }

    /** A leg's reach stopped the body inside a stage: footholds for where the body is */
    void PostureMachine::restartStageHere(){
        planner.neutral.stageAt(planner.pose.z);
        setStep(Step::STAGE_STEP);
    }

    /**
     * STAGE_STEP / STAGE_MOVE of LYING_DOWN and STANDING_UP: the feet settled -> the body moves; at the stage height ->
     * the next stage; a leg's reach stops the body -> the stage from where it is. True when the last stage is done.
     */
    bool PostureMachine::advanceStages(){
        if(step == Step::STAGE_STEP){
            if(areFeetSettled() || isSteppingStuck()){
                setStep(Step::STAGE_MOVE);
            }
        }else if(isAtHeight(stageHeight())){
            return nextStage();
        }else if(planner.heightLimited){
            restartStageHere();
        }
        return false;
    }

    /** STAGE_MOVE done (at the stage height): next stage, or true if it was the last one */
    bool PostureMachine::nextStage(){
        if(stage >= stageCount){
            return true;
        }
        stage++;
        applyStage();
        setStep(Step::STAGE_STEP);
        return false;
    }

    /**
     * LYING_DOWN  PLAN: wait until the body has stopped, plan stages down to restHeight / sideways
     *             STAGE_STEP: every foot steps to the stage's neutral point
     *             STAGE_MOVE: body to the stage height on the planted feet; next stage -> STAGE_STEP
     *             LOWER_ONTO_BELLY: lower restFootLift more (the belly takes the weight)
     *             FEET_TO_REST: the unloaded feet step out to the rest points -> RESTING
     * STANDING_UP PLAN: wait until the body has stopped, plan stages up (from restHeight when resting: the
     *                first step pulls the hovering feet in before they load)
     *             STAGE_STEP, STAGE_MOVE: as above
     *             FEET_TO_WALKING: at standHeight the feet step to the walking neutral points -> STANDING
     * RAISING_LEGS / LOWERING_LEGS: see their steps (Step).
     * A stepping step stuck for STEP_TIMEOUT goes on anyway (isSteppingStuck).
     * If a leg's reach stops the body in STAGE_MOVE: neutral points of where the body is, STAGE_STEP again.
     * Lying down turns the legs sideways (blend 0) only in FEET_TO_REST, standing up turns them to the walking
     * direction in its first, unloaded step.
     */
    void PostureMachine::update(){
        GAIT_PROFILE_SCOPE(POSTURES);
        stepTime += planner.lastDt;
        switch(posture){
            case GaitPlanner::LYING_DOWN:
                if(step == Step::PLAN && !planner.isMovingCommanded() && planner.heightSpeed == 0 && planner.pose.isLevel()){
                    startStages(planner.pose.z, config.restHeight);
                    setStep(Step::STAGE_STEP);
                }else if(step == Step::STAGE_STEP || step == Step::STAGE_MOVE){
                    if(advanceStages()){
                        setStep(Step::LOWER_ONTO_BELLY);
                    }
                }else if(step == Step::LOWER_ONTO_BELLY && isAtHeight(config.restHeight - config.restFootLift)){
                    setRestNeutral();
                    setStep(Step::FEET_TO_REST);
                }else if(step == Step::FEET_TO_REST && (areFeetSettled() || isSteppingStuck())){
                    posture = GaitPlanner::RESTING;
                }
                break;
            case GaitPlanner::STANDING_UP:
                if(step == Step::PLAN && !planner.isMovingCommanded() && planner.heightSpeed == 0 && planner.pose.isLevel()){
                    startStages(GaitMath::maxf(planner.pose.z, config.restHeight), standHeight);
                    setStep(Step::STAGE_STEP);
                }else if(step == Step::STAGE_STEP || step == Step::STAGE_MOVE){
                    if(advanceStages()){
                        setWalkingNeutral();
                        setStep(Step::FEET_TO_WALKING);
                    }
                }else if(step == Step::FEET_TO_WALKING && (areFeetSettled() || isSteppingStuck())){
                    posture = GaitPlanner::STANDING;
                    planner.idleTime = 0;
                }
                break;
            case GaitPlanner::STANDING:
                if(quadWanted != quad){
                    posture = quadWanted ? GaitPlanner::RAISING_LEGS : GaitPlanner::LOWERING_LEGS;
                    setStep(quadWanted ? Step::TO_QUAD_HEIGHT : Step::WAIT_STILL);
                    quadEntry = quadEntryHeight();
                }else if(lieDownPending){
                    // asked in the quadruped mode: the legs are down now
                    lieDownPending = false;
                    startLyingDown();
                }
                break;
            case GaitPlanner::RAISING_LEGS:
                // into the four legs height range on six legs first; a leg's reach stopped the body: from here
                if(step == Step::TO_QUAD_HEIGHT && planner.heightLimited){
                    quadEntry = planner.pose.z;
                }
                if(step == Step::TO_QUAD_HEIGHT && isAtHeight(quadEntry) && isStill()){
                    planner.neutral.setQuad(true);
                    setStep(Step::FEET_TO_QUAD);
                }else if(step == Step::FEET_TO_QUAD && (areFeetSettled() || isSteppingStuck())){
                    setStep(Step::RAISE_LEGS);
                }else if(step == Step::RAISE_LEGS && planner.raised.raiseNext()){
                    quad = true;
                    planner.governor.forgetLimit();
                    posture = GaitPlanner::STANDING;
                    planner.idleTime = 0;
                }
                break;
            case GaitPlanner::LOWERING_LEGS:
                if(step == Step::WAIT_STILL && isStill()){
                    setStep(Step::LOWER_LEGS);
                }else if(step == Step::LOWER_LEGS && planner.raised.lowerNext()){
                    quad = false;
                    planner.governor.forgetLimit();
                    planner.neutral.setQuad(false);
                    setStep(Step::FEET_TO_SIX);
                }else if(step == Step::FEET_TO_SIX && (areFeetSettled() || isSteppingStuck())){
                    posture = GaitPlanner::STANDING;
                    planner.idleTime = 0;
                }
                break;
            default:
                break;
        }
    }

    /** The height the way into the quadruped mode moves the body to: the current one within the range */
    float PostureMachine::quadEntryHeight() const {
        return GaitMath::clampf(planner.pose.z, config.quadMinHeight, GaitMath::minf(config.maxBodyHeight, config.quadMaxHeight));
    }

    /** The body stopped, level, no leg stepping */
    bool PostureMachine::isStill() const {
        if(planner.isMovingCommanded() || planner.heightSpeed != 0 || !planner.pose.isLevel()){
            return false;
        }
        for(int i = 0; i < planner.legCount; i++){
            if(planner.phase[i] == GaitPlanner::SWING){
                return false;
            }
        }
        return true;
    }

    bool PostureMachine::isAtHeight(float height) const {
        return fabsf(planner.pose.z - height) < HEIGHT_TOLERANCE && planner.heightSpeed == 0;
    }

    /** Every foot on the ground at its neutral point */
    bool PostureMachine::areFeetSettled(){
        for(int i = 0; i < planner.legCount; i++){
            if(planner.phase[i] == GaitPlanner::RAISED){
                continue;
            }
            if(planner.phase[i] != GaitPlanner::STANCE || planner.neutralOffset(i) > config.settleTolerance){
                return false;
            }
        }
        return true;
    }
}
