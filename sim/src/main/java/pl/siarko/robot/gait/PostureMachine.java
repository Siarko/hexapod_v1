package pl.siarko.robot.gait;

/**
 * The postures and the transitions between them (GaitPlanner.Posture): lying down and standing up in stages, into and
 * out of the quadruped mode - each a sequence of steps (the body moves, or the feet step). Holds the mode flags:
 * quadWanted (asked for), quad (in it: true from the end of RAISING_LEGS until LOWERING_LEGS has put the legs down -
 * not only while STANDING), lieDownPending (lying down asked for in the quadruped mode - after the legs are down); the
 * legs actually RAISED are in the phases (GaitPlanner.hasRaisedLegs: also during RAISING_LEGS / LOWERING_LEGS), the
 * quadruped neutral points in NeutralPoints.
 *
 * Part of GaitPlanner (its pose, phases, feet, neutral points, raised legs); C++: gait/postureMachine.h.
 */
final class PostureMachine {

    /** A posture transition counts as at its target height within this, mm */
    private static final float HEIGHT_TOLERANCE = 0.05f;
    /**
     * Height change per posture transition stage (one step of every foot each), mm, and stage count limits:
     * 20 -> 50 mm is two stages - feet in and up half way, then the walking footholds and up the rest
     */
    private static final float STAGE_HEIGHT = 20;
    private static final int MIN_STAGES = 2;
    private static final int MAX_STAGES = 4;
    /** A posture stepping step that makes no progress for this long goes on anyway, s */
    private static final float STEP_TIMEOUT = 3;

    /** The steps of a transition (step) - each posture has its own, see update */
    private enum Step {
        /** LYING_DOWN / STANDING_UP: wait until the body has stopped, plan the stages */
        PLAN,
        /** LYING_DOWN / STANDING_UP: every foot steps to the stage's neutral point */
        STAGE_STEP,
        /** LYING_DOWN / STANDING_UP: the body to the stage height on the planted feet; the next stage -> STAGE_STEP */
        STAGE_MOVE,
        /** LYING_DOWN: lower restFootLift more (the belly takes the weight) */
        LOWER_ONTO_BELLY,
        /** LYING_DOWN: the unloaded feet step out to the rest points -> RESTING */
        FEET_TO_REST,
        /** STANDING_UP: at standHeight the feet step to the walking neutral points -> STANDING */
        FEET_TO_WALKING,
        /** RAISING_LEGS: into the four legs height range, on six legs */
        TO_QUAD_HEIGHT,
        /** RAISING_LEGS: the four legs step to their quadruped neutral points */
        FEET_TO_QUAD,
        /** RAISING_LEGS: the front legs up one after the other -> STANDING on four */
        RAISE_LEGS,
        /** LOWERING_LEGS: wait until the body is still */
        WAIT_STILL,
        /** LOWERING_LEGS: the raised legs down one after the other */
        LOWER_LEGS,
        /** LOWERING_LEGS: every foot to the six legs neutral points -> STANDING */
        FEET_TO_SIX
    }

    private final GaitPlanner planner;
    private final GaitConfig config;

    GaitPlanner.Posture posture = GaitPlanner.Posture.STANDING;
    /** Step within a posture transition, see update */
    private Step step = Step.PLAN;
    /** Time spent in the current step, s */
    private float stepTime = 0;
    /** The body height standing up goes to, mm */
    float standHeight;
    /** Transition stages: from start to end height in stageCount equal steps */
    private int stage = 0, stageCount = 1;
    private float stageStartHeight, stageEndHeight;
    /** Quadruped mode wanted (setQuadruped) / in it (see the class doc) */
    boolean quadWanted = false, quad = false;
    /** RAISING_LEGS TO_QUAD_HEIGHT: the height it goes to, mm (fixed at its start: the approach slows down to it) */
    private float quadEntry;
    /** lieDown() in the quadruped mode: lie down once the legs are down */
    private boolean lieDownPending = false;

    PostureMachine(GaitPlanner planner, GaitConfig config) {
        this.planner = planner;
        this.config = config;
    }

    /** GaitPlanner.reset: standing, on six legs */
    void reset() {
        posture = GaitPlanner.Posture.STANDING;
        quadWanted = quad = lieDownPending = false;
    }

    /** GaitPlanner.resetResting: lying on the belly, the feet at the rest points */
    void resting() {
        posture = GaitPlanner.Posture.RESTING;
        setRestNeutral();
    }

    /**
     * Get up from RESTING (or stop lying down) to the given body height, mm - within restHeight..maxBodyHeight (lower
     * the transition never ended); NaN is ignored
     */
    void standUp(float bodyHeight) {
        if (Float.isNaN(bodyHeight)) {
            return;
        }
        lieDownPending = false;
        standHeight = GaitPlanner.clamp(bodyHeight, config.restHeight, config.maxBodyHeight);
        if (posture == GaitPlanner.Posture.RESTING || posture == GaitPlanner.Posture.LYING_DOWN) {
            posture = GaitPlanner.Posture.STANDING_UP;
            setStep(Step.PLAN);
        }
    }

    /**
     * Stop and lie down on the floor (from STANDING or while standing up). In the quadruped mode (or on the way
     * into / out of it) the raised legs are put down first, the mode is left.
     */
    void lieDown() {
        if (quad || posture == GaitPlanner.Posture.RAISING_LEGS || posture == GaitPlanner.Posture.LOWERING_LEGS) {
            quadWanted = false;
            lieDownPending = true;
            return;
        }
        if (posture == GaitPlanner.Posture.STANDING || posture == GaitPlanner.Posture.STANDING_UP) {
            startLyingDown();
        }
    }

    private void startLyingDown() {
        posture = GaitPlanner.Posture.LYING_DOWN;
        setStep(Step.PLAN);
    }

    /**
     * Walk on four legs (true): standing, the four legs left step to their quadruped neutral points, then the
     * front legs go up one after the other and stay there (raisedCoxaTurn, raisedFemur, raisedTibia) - or back on
     * six (false): the front legs down one after the other, then every foot to the six legs neutral points. Asked
     * while lying or standing up: it happens once standing. A transition always finishes; the other one follows.
     */
    void setQuadruped(boolean on) {
        quadWanted = on;
        if (on) {
            lieDownPending = false;
        }
    }

    /**
     * Height speed a posture transition wants: towards its target height, slowing down to arrive
     * without overshooting (v = sqrt(2 a d)); 0 when there or not moving the body.
     */
    float speed() {
        float target = targetHeight();
        if (Float.isNaN(target)) {
            return 0;
        }
        float distance = target - planner.getPose().z;
        if (Math.abs(distance) < HEIGHT_TOLERANCE) {
            return 0;
        }
        float speed = Math.min(config.postureHeightSpeed, (float) Math.sqrt(2 * config.postureHeightAcceleration * Math.abs(distance)));
        return distance > 0 ? speed : -speed;
    }

    /** NaN: the current step does not move the body */
    private float targetHeight() {
        switch (posture) {
            case LYING_DOWN:
                return step == Step.STAGE_MOVE ? stageHeight() : step == Step.LOWER_ONTO_BELLY ? config.restHeight - config.restFootLift : Float.NaN;
            case STANDING_UP:
                return step == Step.STAGE_MOVE ? stageHeight() : Float.NaN;
            case RAISING_LEGS:
                return step == Step.TO_QUAD_HEIGHT ? quadEntry : Float.NaN;
            default:
                return Float.NaN;
        }
    }

    /** Standing still: after settleDelay. Posture transitions: in their stepping steps */
    boolean shouldSettle() {
        if (planner.tiltBlockingLeg >= 0) {
            return true;
        }
        switch (posture) {
            case STANDING:
                // not while the stick tilts the body: the neutral points move with the tilt, the feet would
                // shuffle (standing tilted they stay put)
                return planner.idleTime > config.settleDelay && planner.tiltRoll == 0 && planner.tiltPitch == 0;
            case LYING_DOWN:
                return step == Step.STAGE_STEP || step == Step.FEET_TO_REST;
            case STANDING_UP:
                return step == Step.STAGE_STEP || step == Step.FEET_TO_WALKING;
            case RAISING_LEGS:
                return step == Step.FEET_TO_QUAD;
            case LOWERING_LEGS:
                return step == Step.FEET_TO_SIX;
            default:
                return false;
        }
    }

    private void setStep(Step next) {
        step = next;
        stepTime = 0;
    }

    /**
     * A stepping step that can't finish (a foothold blocked by a neighbour that is already where it
     * should be) must not keep the robot stepping forever: after STEP_TIMEOUT with no leg in the air the
     * transition goes on with the footholds as they are
     */
    private boolean isSteppingStuck() {
        if (stepTime < STEP_TIMEOUT) {
            return false;
        }
        for (int i = 0; i < planner.getLegCount(); i++) {
            if (planner.phase[i] == GaitPlanner.Phase.SWING || planner.raised.isMoving(i)) {
                return false;
            }
        }
        return true;
    }

    /** The rest points: straight out sideways, middle of the reach at restHeight - only ever reached unloaded */
    private void setRestNeutral() {
        planner.neutral.rest(config.restHeight);
    }

    /** Plan the stages from fromHeight to toHeight */
    private void startStages(float fromHeight, float toHeight) {
        stageStartHeight = fromHeight;
        stageEndHeight = toHeight;
        stageCount = (int) Math.ceil(Math.abs(toHeight - fromHeight) / STAGE_HEIGHT);
        stageCount = Math.max(MIN_STAGES, Math.min(MAX_STAGES, stageCount));
        stage = 1;
        applyStage();
    }

    private float stageHeight() {
        return stageStartHeight + (stageEndHeight - stageStartHeight) * stage / stageCount;
    }

    /**
     * Neutral points of the current stage (the body is where the stage starts): walking coxa direction,
     * a foothold reachable over the whole stage
     */
    private void applyStage() {
        planner.neutral.stage(stageHeight(), planner.getPose().z);
    }

    /** Walking neutral points for the current height */
    private void setWalkingNeutral() {
        planner.neutral.walking();
    }

    /** A leg's reach stopped the body inside a stage: footholds for where the body is */
    private void restartStageHere() {
        planner.neutral.stageAt(planner.getPose().z);
        setStep(Step.STAGE_STEP);
    }

    /**
     * STAGE_STEP / STAGE_MOVE of LYING_DOWN and STANDING_UP: the feet settled -> the body moves; at the stage height ->
     * the next stage; a leg's reach stops the body -> the stage from where it is. True when the last stage is done.
     */
    private boolean advanceStages() {
        if (step == Step.STAGE_STEP) {
            if (areFeetSettled() || isSteppingStuck()) {
                setStep(Step.STAGE_MOVE);
            }
        } else if (isAtHeight(stageHeight())) {
            return nextStage();
        } else if (planner.heightLimited) {
            restartStageHere();
        }
        return false;
    }

    /** STAGE_MOVE done (at the stage height): next stage, or true if it was the last one */
    private boolean nextStage() {
        if (stage >= stageCount) {
            return true;
        }
        stage++;
        applyStage();
        setStep(Step.STAGE_STEP);
        return false;
    }

    /**
     * Posture transitions, step by step:
     * LYING_DOWN  PLAN: wait until the body has stopped, plan stages down to restHeight / sideways
     *             STAGE_STEP: every foot steps to the stage's neutral point
     *             STAGE_MOVE: body to the stage height on the planted feet; next stage -> STAGE_STEP
     *             LOWER_ONTO_BELLY: lower restFootLift more (the belly takes the weight)
     *             FEET_TO_REST: the unloaded feet step out to the rest points -> RESTING
     * STANDING_UP PLAN: wait until the body has stopped, plan stages up to standHeight (from restHeight when
     *                resting: the first step pulls the hovering feet in before they load)
     *             STAGE_STEP, STAGE_MOVE: as above
     *             FEET_TO_WALKING: at standHeight the feet step to the walking neutral points -> STANDING
     * RAISING_LEGS / LOWERING_LEGS: see their step constants.
     * A stepping step stuck for STEP_TIMEOUT goes on anyway (isSteppingStuck).
     * If a leg's reach stops the body in STAGE_MOVE, the feet step to the neutral points of where the body is
     * (STAGE_STEP again) and it continues from there. Lying down ends with blend 0 (sideways) only in FEET_TO_REST,
     * standing up switches to the walking direction in its first (unloaded) step.
     */
    void update() {
        stepTime += planner.lastDt;
        switch (posture) {
            case LYING_DOWN:
                if (step == Step.PLAN && !planner.isMovingCommanded() && planner.heightSpeed == 0 && planner.getPose().isLevel()) {
                    startStages(planner.getPose().z, config.restHeight);
                    setStep(Step.STAGE_STEP);
                } else if (step == Step.STAGE_STEP || step == Step.STAGE_MOVE) {
                    if (advanceStages()) {
                        setStep(Step.LOWER_ONTO_BELLY);
                    }
                } else if (step == Step.LOWER_ONTO_BELLY && isAtHeight(config.restHeight - config.restFootLift)) {
                    setRestNeutral();
                    setStep(Step.FEET_TO_REST);
                } else if (step == Step.FEET_TO_REST && (areFeetSettled() || isSteppingStuck())) {
                    posture = GaitPlanner.Posture.RESTING;
                }
                break;
            case STANDING_UP:
                if (step == Step.PLAN && !planner.isMovingCommanded() && planner.heightSpeed == 0 && planner.getPose().isLevel()) {
                    startStages(Math.max(planner.getPose().z, config.restHeight), standHeight);
                    setStep(Step.STAGE_STEP);
                } else if (step == Step.STAGE_STEP || step == Step.STAGE_MOVE) {
                    if (advanceStages()) {
                        setWalkingNeutral();
                        setStep(Step.FEET_TO_WALKING);
                    }
                } else if (step == Step.FEET_TO_WALKING && (areFeetSettled() || isSteppingStuck())) {
                    posture = GaitPlanner.Posture.STANDING;
                    planner.idleTime = 0;
                }
                break;
            case STANDING:
                if (quadWanted != quad) {
                    posture = quadWanted ? GaitPlanner.Posture.RAISING_LEGS : GaitPlanner.Posture.LOWERING_LEGS;
                    setStep(quadWanted ? Step.TO_QUAD_HEIGHT : Step.WAIT_STILL);
                    quadEntry = quadEntryHeight();
                } else if (lieDownPending) {
                    // asked in the quadruped mode: the legs are down now
                    lieDownPending = false;
                    startLyingDown();
                }
                break;
            case RAISING_LEGS:
                // into the four legs height range on six legs first; a leg's reach stopped the body: from here
                if (step == Step.TO_QUAD_HEIGHT && planner.heightLimited) {
                    quadEntry = planner.getPose().z;
                }
                if (step == Step.TO_QUAD_HEIGHT && isAtHeight(quadEntry) && isStill()) {
                    planner.neutral.setQuad(true);
                    setStep(Step.FEET_TO_QUAD);
                } else if (step == Step.FEET_TO_QUAD && (areFeetSettled() || isSteppingStuck())) {
                    setStep(Step.RAISE_LEGS);
                } else if (step == Step.RAISE_LEGS && planner.raised.raiseNext()) {
                    quad = true;
                    planner.governor.forgetLimit();
                    posture = GaitPlanner.Posture.STANDING;
                    planner.idleTime = 0;
                }
                break;
            case LOWERING_LEGS:
                if (step == Step.WAIT_STILL && isStill()) {
                    setStep(Step.LOWER_LEGS);
                } else if (step == Step.LOWER_LEGS && planner.raised.lowerNext()) {
                    quad = false;
                    planner.governor.forgetLimit();
                    planner.neutral.setQuad(false);
                    setStep(Step.FEET_TO_SIX);
                } else if (step == Step.FEET_TO_SIX && (areFeetSettled() || isSteppingStuck())) {
                    posture = GaitPlanner.Posture.STANDING;
                    planner.idleTime = 0;
                }
                break;
            default:
                break;
        }
    }

    /** The height the way into the quadruped mode moves the body to: the current one within the range */
    private float quadEntryHeight() {
        return GaitPlanner.clamp(planner.getPose().z, config.quadMinHeight, Math.min(config.maxBodyHeight, config.quadMaxHeight));
    }

    /** The body stopped, level, no leg stepping */
    private boolean isStill() {
        if (planner.isMovingCommanded() || planner.heightSpeed != 0 || !planner.getPose().isLevel()) {
            return false;
        }
        for (int i = 0; i < planner.getLegCount(); i++) {
            if (planner.phase[i] == GaitPlanner.Phase.SWING) {
                return false;
            }
        }
        return true;
    }

    private boolean isAtHeight(float height) {
        return Math.abs(planner.getPose().z - height) < HEIGHT_TOLERANCE && planner.heightSpeed == 0;
    }

    /** Every foot on the ground at its neutral point */
    private boolean areFeetSettled() {
        for (int i = 0; i < planner.getLegCount(); i++) {
            if (planner.phase[i] == GaitPlanner.Phase.RAISED) {
                continue;
            }
            if (planner.phase[i] != GaitPlanner.Phase.STANCE || planner.neutralOffset(i) > config.settleTolerance) {
                return false;
            }
        }
        return true;
    }
}
