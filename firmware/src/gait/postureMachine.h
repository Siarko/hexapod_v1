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
     * flags: quadWanted (asked for), quad (in it: the front legs held up, STANDING), lieDownPending (lying down asked
     * for in the quadruped mode - after the legs are down); the legs actually RAISED are in the phases
     * (GaitPlanner::hasRaisedLegs: also during RAISING_LEGS / LOWERING_LEGS), the quadruped neutral points in
     * NeutralPoints.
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
        /** Get up from RESTING (or stop lying down) to the given body height, mm */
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
        /** Quadruped mode wanted (setQuadruped) / in it (the front legs held up, STANDING) */
        bool quadWanted = false, quad = false;

    private:
        // --- the steps of a transition (step) ---
        /** LYING_DOWN / STANDING_UP: wait until the body has stopped, plan the stages */
        static const int PLAN = 0;
        /** LYING_DOWN / STANDING_UP: every foot steps to the stage's neutral point */
        static const int STAGE_STEP = 1;
        /** LYING_DOWN / STANDING_UP: the body to the stage height on the planted feet; the next stage -> STAGE_STEP */
        static const int STAGE_MOVE = 2;
        /** LYING_DOWN: lower restFootLift more (the belly takes the weight) */
        static const int LOWER_ONTO_BELLY = 3;
        /** LYING_DOWN: the unloaded feet step out to the rest points -> RESTING */
        static const int FEET_TO_REST = 4;
        /** STANDING_UP: at standHeight the feet step to the walking neutral points -> STANDING */
        static const int FEET_TO_WALKING = 3;
        /** RAISING_LEGS: into the four legs height range, on six legs */
        static const int TO_QUAD_HEIGHT = 0;
        /** RAISING_LEGS: the four legs step to their quadruped neutral points */
        static const int FEET_TO_QUAD = 1;
        /** RAISING_LEGS: the front legs up one after the other -> STANDING on four */
        static const int RAISE_LEGS = 2;
        /** LOWERING_LEGS: wait until the body is still */
        static const int WAIT_STILL = 0;
        /** LOWERING_LEGS: the raised legs down one after the other */
        static const int LOWER_LEGS = 1;
        /** LOWERING_LEGS: every foot to the six legs neutral points -> STANDING */
        static const int FEET_TO_SIX = 2;

        GaitPlanner& planner;
        const GaitConfig& config;
        /** Step within a posture transition, see update */
        int step = 0;
        /** Time spent in the current step, s */
        float stepTime = 0;
        /** Transition stages: from start to end height in stageCount equal steps */
        int stage = 0, stageCount = 1;
        float stageStartHeight = 0, stageEndHeight = 0;
        /** lieDown() in the quadruped mode: lie down once the legs are down */
        bool lieDownPending = false;

        float targetHeight() const;
        void setStep(int next);
        bool isSteppingStuck() const;
        void setWalkingNeutral();
        void setRestNeutral();
        void startStages(float fromHeight, float toHeight);
        float stageHeight() const;
        void applyStage();
        void restartStageHere();
        bool nextStage();
        float quadEntryHeight() const;
        bool isStill() const;
        bool isAtHeight(float height) const;
        bool areFeetSettled();
    };
}

#endif
