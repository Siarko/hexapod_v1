#ifndef CONTROL_MANUAL_POSE_H2S_H
#define CONTROL_MANUAL_POSE_H2S_H

#include <stdint.h>
#include "../gait/robotGeometry.h"

namespace Manual {

    /** Joint angles in a pose: 3 per leg */
    const int POSE_JOINTS = Gait::RobotGeometry::LEG_COUNT * 3;

    /** From the remote: geometric joint angles, planner legs in order, coxa / femur / tibia, rad */
    struct Pose{
        float joints[POSE_JOINTS] = {};
        uint32_t receivedMs = 0;
    };
}

#endif
