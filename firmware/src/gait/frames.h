#ifndef GAIT_FRAMES_H2S_H
#define GAIT_FRAMES_H2S_H

#include "gaitMath.h"
#include "robotGeometry.h"

/*
 * Transformations between coordinate frames (port of pl.siarko.robot.Frames). Input as separate
 * floats, output to out[0..2] - out may alias nothing but itself.
 *
 * world - fixed to the ground, z = 0 is the floor
 * body  - origin at the body centre (coxa plane), rotated by pose.yaw
 * leg   - origin at the coxa axis, rotated by mount.frameAngle
 */
namespace Gait {
    namespace Frames {

        inline void worldToBody(const BodyPose& pose, float x, float y, float z, float* out){
            float dx = x - pose.x;
            float dy = y - pose.y;
            float c = (float)GaitMath::cos(-pose.yaw);
            float s = (float)GaitMath::sin(-pose.yaw);
            out[0] = dx * c - dy * s;
            out[1] = dx * s + dy * c;
            out[2] = z - pose.z;
        }

        inline void bodyToWorld(const BodyPose& pose, float x, float y, float z, float* out){
            float c = (float)GaitMath::cos(pose.yaw);
            float s = (float)GaitMath::sin(pose.yaw);
            out[0] = x * c - y * s + pose.x;
            out[1] = x * s + y * c + pose.y;
            out[2] = z + pose.z;
        }

        inline void bodyToLeg(const LegMount& mount, float x, float y, float z, float* out){
            float dx = x - mount.x;
            float dy = y - mount.y;
            float c = (float)GaitMath::cos(-mount.frameAngle);
            float s = (float)GaitMath::sin(-mount.frameAngle);
            out[0] = dx * c - dy * s;
            out[1] = dx * s + dy * c;
            out[2] = z - mount.z;
        }

        inline void legToBody(const LegMount& mount, float x, float y, float z, float* out){
            float c = (float)GaitMath::cos(mount.frameAngle);
            float s = (float)GaitMath::sin(mount.frameAngle);
            out[0] = x * c - y * s + mount.x;
            out[1] = x * s + y * c + mount.y;
            out[2] = z + mount.z;
        }
    }
}

#endif
