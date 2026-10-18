#ifndef ROBOT_GEOMETRY_H2S_H
#define ROBOT_GEOMETRY_H2S_H

#include <math.h>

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

    /** Body in the world: x/y on the ground, z = body (coxa plane) height above the ground, yaw */
    struct BodyPose{
        float x = 0, y = 0, z = 0, yaw = 0;

        BodyPose& set(float nx, float ny, float nz, float nyaw){
            x = nx;
            y = ny;
            z = nz;
            yaw = nyaw;
            return *this;
        }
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
