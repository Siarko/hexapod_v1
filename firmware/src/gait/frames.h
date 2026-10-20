#ifndef GAIT_FRAMES_H2S_H
#define GAIT_FRAMES_H2S_H

#include "gaitMath.h"
#include "robotGeometry.h"

/*
 * Transformations between coordinate frames (port of pl.siarko.robot.Frames). Input as separate
 * floats, output to out[0..2] - out may alias nothing but itself.
 *
 * world - fixed to the ground, z = 0 is the floor
 * level - origin at the body centre (coxa plane), rotated by pose.yaw only: the body without its tilt, the floor
 *         at z = -pose.z (the gait planner plans in it)
 * body  - origin at the body centre (coxa plane), rotated by pose.roll, then pose.pitch, then pose.yaw
 * leg   - origin at the coxa axis, rotated by mount.frameAngle
 */
namespace Gait {
    namespace Frames {

        /** World -> the level body frame: the body's position, height and yaw, without its tilt */
        inline void worldToLevel(const BodyPose& pose, float x, float y, float z, float* out){
            float dx = x - pose.x;
            float dy = y - pose.y;
            float c, s;
            pose.toBodyTrig(c, s);
            out[0] = dx * c - dy * s;
            out[1] = dx * s + dy * c;
            out[2] = z - pose.z;
        }

        inline void levelToWorld(const BodyPose& pose, float x, float y, float z, float* out){
            float c, s;
            pose.toWorldTrig(c, s);
            out[0] = x * c - y * s + pose.x;
            out[1] = x * s + y * c + pose.y;
            out[2] = z + pose.z;
        }

        /** Level body frame -> body frame: undo the pitch (about x), then the roll (about y) */
        inline void levelToBody(float cr, float sr, float cp, float sp, float x, float y, float z, float* out){
            float py = y * cp + z * sp;
            float pz = -y * sp + z * cp;
            out[0] = x * cr - pz * sr;
            out[1] = py;
            out[2] = x * sr + pz * cr;
        }

        /** Body frame -> level body frame: roll (about y), then pitch (about x) */
        inline void bodyToLevel(float cr, float sr, float cp, float sp, float x, float y, float z, float* out){
            float rx = x * cr + z * sr;
            float rz = -x * sr + z * cr;
            out[0] = rx;
            out[1] = y * cp - rz * sp;
            out[2] = y * sp + rz * cp;
        }

        /** A level body (roll = pitch = 0) takes the same arithmetic as before the tilt existed */
        inline void worldToBody(const BodyPose& pose, float x, float y, float z, float* out){
            worldToLevel(pose, x, y, z, out);
            if(pose.isLevel()){
                return;
            }
            levelToBody((float)GaitMath::cos(pose.roll), (float)GaitMath::sin(pose.roll),
                        (float)GaitMath::cos(pose.pitch), (float)GaitMath::sin(pose.pitch), out[0], out[1], out[2], out);
        }

        inline void bodyToWorld(const BodyPose& pose, float x, float y, float z, float* out){
            if(!pose.isLevel()){
                bodyToLevel((float)GaitMath::cos(pose.roll), (float)GaitMath::sin(pose.roll),
                            (float)GaitMath::cos(pose.pitch), (float)GaitMath::sin(pose.pitch), x, y, z, out);
                x = out[0];
                y = out[1];
                z = out[2];
            }
            levelToWorld(pose, x, y, z, out);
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
