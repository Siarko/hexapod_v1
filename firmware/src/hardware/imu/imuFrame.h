#ifndef IMU_FRAME_H2S_H
#define IMU_FRAME_H2S_H

#include <math.h>
#include <stdint.h>

/*
 * The IMU's sample in the planner's terms (no Arduino - host tested): the body frame (+X right, +Y forward, Z up),
 * roll > 0 = the right side down, pitch > 0 = the front up, body -> world = roll (about y), then pitch (about x) - as
 * Gait::BodyPose. The sensor's mounting: a matrix of its axes in the body frame (Board::IMU_TO_BODY).
 */
namespace ImuFrame {

    struct Body{
        bool valid = false;
        uint32_t ms = 0;            // millis() of the reading
        float roll = 0, pitch = 0;  // rad
        float rollRate = 0, pitchRate = 0, yawRate = 0;   // rad/s, yaw > 0 = counter-clockwise from above
    };

    /** body = mount * sensor */
    inline void rotate(const int8_t mount[3][3], const float* sensor, float* body){
        for(int r = 0; r < 3; r++){
            body[r] = mount[r][0] * sensor[0] + mount[r][1] * sensor[1] + mount[r][2] * sensor[2];
        }
    }

    /**
     * @param up the up direction in the sensor frame (the DMP's "gravity": (0, 0, 1) lying flat), any length
     * @param gyroDeg rotation about the sensor's axes, deg/s (right handed)
     */
    inline Body toBody(const int8_t mount[3][3], const float* up, const float* gyroDeg, uint32_t ms){
        float u[3], w[3];
        rotate(mount, up, u);
        rotate(mount, gyroDeg, w);
        // the up vector of a body tilted by roll, then pitch: (-sin r cos p, sin p, cos r cos p)
        Body b;
        b.valid = true;
        b.ms = ms;
        b.roll = atan2f(-u[0], u[2]);
        b.pitch = atan2f(u[1], sqrtf(u[0] * u[0] + u[2] * u[2]));
        const float toRad = 3.14159265f / 180.0f;
        b.pitchRate = w[0] * toRad;   // about +X: the front up
        b.rollRate = w[1] * toRad;    // about +Y: the right side down
        b.yawRate = w[2] * toRad;
        return b;
    }
}

#endif
