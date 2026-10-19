#ifndef ROBOT_GEOMETRY_H2S_H
#define ROBOT_GEOMETRY_H2S_H

#include <math.h>
#include "gaitMath.h"

/*
 * Port of the simulator's pl.siarko.robot core (RobotGeometry, LegMount, JointAngles, BodyPose).
 * Lengths in mm, angles in radians. Body frame: x/y horizontal, z up.
 */
namespace Gait {

    /** Where a leg is attached to the body and how its local frame is oriented */
    struct LegMount{
        /** Coxa joint axis position in the body frame */
        float x, y, z;
        /** Rotation of the leg's local frame around body Z (0 = leg frame +X equals body +X) */
        float frameAngle;
        /** Angle in the leg frame around which the coxa servo range is centred */
        float coxaCenter;
        /** cos/sin of -frameAngle and frameAngle, computed once (Frames would otherwise on every call) */
        float toLegCos, toLegSin, toBodyCos, toBodySin;

        LegMount(float x, float y, float z, float frameAngle, float coxaCenter)
            : x(x), y(y), z(z), frameAngle(frameAngle), coxaCenter(coxaCenter),
              toLegCos((float)GaitMath::cos(-frameAngle)), toLegSin((float)GaitMath::sin(-frameAngle)),
              toBodyCos((float)GaitMath::cos(frameAngle)), toBodySin((float)GaitMath::sin(frameAngle)){}

        /** Direction the leg points to when the coxa servo is centred, in the body frame */
        float neutralHeading() const { return frameAngle + coxaCenter; }
    };

    /**
     * Geometric joint angles of one leg, radians.
     * coxa  - rotation around the vertical axis (0 = along leg frame +X)
     * femur - elevation of the femur (0 = horizontal, positive = down)
     * tibia - knee bend relative to a straight femur-tibia line (positive = foot towards the body/down)
     */
    struct JointAngles{
        float coxa = 0, femur = 0, tibia = 0;

        void set(float c, float f, float t){
            coxa = c;
            femur = f;
            tibia = t;
        }
    };

    /**
     * Body in the world: x/y on the ground, z = body (coxa plane) height above the ground, yaw; tilt (body ->
     * world = roll, then pitch, then yaw): roll about the body's forward axis (y, > 0 = the right side down),
     * pitch about its sideways axis (x, > 0 = the front up)
     */
    struct BodyPose{
        float x = 0, y = 0, z = 0, yaw = 0;
        float roll = 0, pitch = 0;

        bool isLevel() const { return roll == 0 && pitch == 0; }

        /** cos/sin of -yaw (world -> body) and yaw (body -> world), cached for the last yaw seen */
        void toBodyTrig(float& c, float& s) const {
            if(!(toBodyYaw == yaw)){
                toBodyYaw = yaw;
                toBodyCos = (float)GaitMath::cos(-yaw);
                toBodySin = (float)GaitMath::sin(-yaw);
            }
            c = toBodyCos;
            s = toBodySin;
        }
        void toWorldTrig(float& c, float& s) const {
            if(!(toWorldYaw == yaw)){
                toWorldYaw = yaw;
                toWorldCos = (float)GaitMath::cos(yaw);
                toWorldSin = (float)GaitMath::sin(yaw);
            }
            c = toWorldCos;
            s = toWorldSin;
        }

        /** A level body (no roll / pitch) */
        BodyPose& set(float nx, float ny, float nz, float nyaw){
            return set(nx, ny, nz, nyaw, 0, 0);
        }

        BodyPose& set(float nx, float ny, float nz, float nyaw, float nroll, float npitch){
            x = nx;
            y = ny;
            z = nz;
            yaw = nyaw;
            roll = nroll;
            pitch = npitch;
            return *this;
        }

    private:
        mutable float toBodyYaw = NAN, toBodyCos = 1, toBodySin = 0;
        mutable float toWorldYaw = NAN, toWorldCos = 1, toWorldSin = 0;
    };

    namespace RobotGeometry {
        const float COXA_LENGTH = 27.0f;
        const float FEMUR_LENGTH = 42.5f;
        const float TIBIA_LENGTH = 89.0f;
        /** Full range of motion of every servo */
        const float SERVO_RANGE = (float)(145 * (M_PI / 180.0));
        /** Simulator model: tibia servo range centre relative to a straight femur-tibia line */
        const float TIBIA_ANGLE_OFFSET = 1.26536371f;
        const float MAX_LEG_LENGTH = COXA_LENGTH + FEMUR_LENGTH + TIBIA_LENGTH;

        const int LEG_COUNT = 6;
        const float PI_F = (float)M_PI;
        const float DEG_45 = PI_F / 4;

        /**
         * Legs on the -X side have their local frame rotated by 180 degrees (not mirrored - the sense
         * of rotation stays the same). Front and back legs point 45 degrees away from the middle ones.
         * Numbered around the body: neighbours are i-1 and i+1.
         */
        const LegMount LEGS[LEG_COUNT] = {
            {-37.0f, 70.0f, 0, PI_F, -DEG_45},
            {-50.5f, 0, 0, PI_F, 0},
            {-37.0f, -70.0f, 0, PI_F, DEG_45},
            {37.0f, -70.0f, 0, 0, -DEG_45},
            {50.5f, 0, 0, 0, 0},
            {37.0f, 70.0f, 0, 0, DEG_45},
        };
    }
}

#endif
