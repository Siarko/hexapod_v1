#ifndef GAIT_POSTURE_MACHINE_H2S_H
#define GAIT_POSTURE_MACHINE_H2S_H

#include "robotGeometry.h"
#include "gaitConfig.h"
#include "gaitTypes.h"

namespace Gait {

    class GaitPlanner;

    /**
     * The postures and the transitions between them (GaitPlanner::Posture): lying down and standing up in stages, into
     * and out of the quadruped mode - each a sequence of steps (the body moves, or the feet step). Holds the mode
     * flags: quadWanted (asked for), quad (in it: true from the end of RAISING_LEGS until LOWERING_LEGS has put the
     * legs down - not only while STANDING), lieDownPending (lying down asked for in the quadruped mode - after the legs
     * are down); the legs actually RAISED are in the phases (GaitPlanner::hasRaisedLegs: also during RAISING_LEGS /
     * LOWERING_LEGS), the quadruped neutral points in NeutralPoints.
     *
     * Part of GaitPlanner (its pose, phases, feet, neutral points, raised legs) - port of
     * pl.siarko.robot.gait.PostureMachine.
     */
    class PostureMachine{
    public:
        PostureMachine(GaitPlanner& planner, const GaitConfig& config) : planner(planner), config(config){}

        /** GaitPlanner::reset: standing, on six legs */
        void reset();
        /** GaitPlanner::resetResting: lying on the belly, the feet at the rest points */
        void resting();
        /**
         * Get up from RESTING (or stop lying down) to the given body height, mm - within restHeight..maxBodyHeight
         * (lower the transition never ended); NaN is ignored
         */
        void standUp(float bodyHeight);
        /** Stop and lie down (from STANDING or while standing up); in the quadruped mode the legs go down first */
        void lieDown();
        /** Walk on four legs (true) or six (false) - once standing; a transition always finishes */
        void setQuadruped(bool on);
        /** One step of the posture logic (after the legs moved) */
        void update();
        /** Height speed a posture transition wants, mm/s (0: there, or the step does not move the body) */
        float speed();
        /** Standing still: after settleDelay. Posture transitions: in their stepping steps */
        bool shouldSettle() const;

        GaitTypes::Posture posture = GaitTypes::STANDING;
        /** The body height standing up goes to, mm */
        float standHeight = 0;
        /** Quadruped mode wanted (setQuadruped) / in it (see the class doc) */
        bool quadWanted = false, quad = false;

    private:
        /** The steps of a transition (step) - each posture has its own, see update */
        enum class Step{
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
        };

        GaitPlanner& planner;
        const GaitConfig& config;
        /** Step within a posture transition, see update */
        Step step = Step::PLAN;
        /** Time spent in the current step, s */
        float stepTime = 0;
        /** Transition stages: from start to end height in stageCount equal steps */
        int stage = 0, stageCount = 1;
        float stageStartHeight = 0, stageEndHeight = 0;
        /** RAISING_LEGS TO_QUAD_HEIGHT: the height it goes to, mm (fixed at its start: the approach slows down to it) */
        float quadEntry = 0;
        /** lieDown() in the quadruped mode: lie down once the legs are down */
        bool lieDownPending = false;

        float targetHeight() const;
        void setStep(Step next);
        void startLyingDown();
        bool isSteppingStuck() const;
        void setWalkingNeutral();
        void setRestNeutral();
        void startStages(float fromHeight, float toHeight);
        float stageHeight() const;
        void applyStage();
        void restartStageHere();
        bool advanceStages();
        bool nextStage();
        float quadEntryHeight() const;
        bool isStill() const;
        bool isAtHeight(float height) const;
        bool areFeetSettled();
    };
}

#endif
