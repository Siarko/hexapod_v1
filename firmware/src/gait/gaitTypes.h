#ifndef GAIT_TYPES_H2S_H
#define GAIT_TYPES_H2S_H

namespace Gait {

    /** The planner's enums (GaitPlanner::Phase, GaitPlanner::STANDING...) - here so its parts can use them too */
    struct GaitTypes{
        /**
         * STANCE: the foot on the ground. SWING: stepping. RAISED: out of the gait, off the ground (quadruped
         * mode: the front legs) - on its way up, held up, or on its way down to a foothold.
         */
        enum Phase { STANCE, SWING, RAISED };

        /**
         * RESTING: lying on the floor, legs straight out sideways (parallel), feet just above the floor -
         * the belly takes the weight. STANDING: walking; motion commands are ignored otherwise.
         * Transitions go in stages of ~20 mm (PostureMachine STAGE_HEIGHT): every foot steps to a foothold reachable
         * over the whole next stage (at most 115 mm out, NeutralPoints TRANSITION_RADIUS - less torque), then the body
         * moves to the stage height on the planted feet; loaded legs keep the walking coxa direction, the sideways
         * rest points are reached in the air while the belly carries the body. The feet never slide. See GaitPlanner.java.
         * RAISING_LEGS / LOWERING_LEGS: into / out of the quadruped mode (setQuadruped), standing.
         */
        /** Wire format (the black box's tick.posture, robotState's names): values fixed - see BoardMode::Mode */
        enum Posture { RESTING = 0, STANDING_UP = 1, STANDING = 2, LYING_DOWN = 3, RAISING_LEGS = 4, LOWERING_LEGS = 5 };
    };
}

#endif
