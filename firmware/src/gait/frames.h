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

        /** A level body (roll = pitch = 0) takes the same arithmetic as before the tilt existed */
        inline void worldToBody(const BodyPose& pose, float x, float y, float z, float* out){
            float dx = x - pose.x;
            float dy = y - pose.y;
            float c, s;
            pose.toBodyTrig(c, s);
            float bx = dx * c - dy * s;
            float by = dx * s + dy * c;
            float bz = z - pose.z;
            if(pose.isLevel()){
                out[0] = bx;
                out[1] = by;
                out[2] = bz;
                return;
            }
            // undo the pitch (about x), then the roll (about y)
            float cp = (float)GaitMath::cos(pose.pitch), sp = (float)GaitMath::sin(pose.pitch);
            float py = by * cp + bz * sp;
            float pz = -by * sp + bz * cp;
            float cr = (float)GaitMath::cos(pose.roll), sr = (float)GaitMath::sin(pose.roll);
            out[0] = bx * cr - pz * sr;
            out[1] = py;
            out[2] = bx * sr + pz * cr;
        }

        inline void bodyToWorld(const BodyPose& pose, float x, float y, float z, float* out){
            if(!pose.isLevel()){
                // roll (about y), then pitch (about x)
                float cr = (float)GaitMath::cos(pose.roll), sr = (float)GaitMath::sin(pose.roll);
                float rx = x * cr + z * sr;
                float rz = -x * sr + z * cr;
                float cp = (float)GaitMath::cos(pose.pitch), sp = (float)GaitMath::sin(pose.pitch);
                float py = y * cp - rz * sp;
                float pz = y * sp + rz * cp;
                x = rx;
                y = py;
                z = pz;
            }
            float c, s;
            pose.toWorldTrig(c, s);
            out[0] = x * c - y * s + pose.x;
            out[1] = x * s + y * c + pose.y;
            out[2] = z + pose.z;
        }

        inline void bodyToLeg(const LegMount& mount, float x, float y, float z, float* out){
            float dx = x - mount.x;
            float dy = y - mount.y;
            float c = mount.toLegCos;
            float s = mount.toLegSin;
            out[0] = dx * c - dy * s;
            out[1] = dx * s + dy * c;
            out[2] = z - mount.z;
        }

        inline void legToBody(const LegMount& mount, float x, float y, float z, float* out){
            float c = mount.toBodyCos;
            float s = mount.toBodySin;
            out[0] = x * c - y * s + mount.x;
            out[1] = x * s + y * c + mount.y;
            out[2] = z + mount.z;
        }
    }
}

#endif
