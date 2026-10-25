#ifndef IMU_FRAME_H2S_H
#define IMU_FRAME_H2S_H

#include <math.h>
#include <stdint.h>

/*
 * The IMU's sample in the planner's terms (no Arduino - host tested), the body frame: +X right, +Y forward, Z up.
 *
 * The orientation is the up vector - where up is, seen from the body: a unit vector, defined in every orientation (the
 * robot picked up, fallen over, upside down). Roll / pitch (as Gait::BodyPose: roll > 0 = the right side down, pitch > 0
 * = the front up, body -> world = roll about y, then pitch about x) are derived from it and meaningful only while the
 * body is upright (Euler angles: past 90 deg pitch the roll flips by 180 - the user saw the view turn about the
 * vertical, 2026-10-25). The sensor's mounting: a matrix of its axes in the body frame (Board::IMU_TO_BODY); the level
 * reference (a calibration lying on a level floor) a rotation that takes the up vector measured then to straight up.
 */
namespace ImuFrame {

    /** Roll / pitch are given up to this total tilt, rad (60 deg - the body never tilts beyond ~20 on purpose) */
    const float USABLE_TILT = 1.0471976f;
    /** Tipped over / picked up beyond this tilt, upside down beyond 90 deg, rad */
    const float TIPPED_TILT = 0.7853982f;
    const float UPSIDE_DOWN_TILT = 1.5707964f;

    enum State : uint8_t { UPRIGHT = 0, TIPPED = 1, UPSIDE_DOWN = 2 };

    inline const char* stateName(State s){
        return s == UPRIGHT ? "upright" : s == TIPPED ? "tipped" : "upsideDown";
    }

    struct Body{
        bool valid = false;
        uint32_t ms = 0;                // millis() of the reading
        float up[3] = {0, 0, 1};        // world up in the body frame, unit
        float tilt = 0;                 // between the body's Z and world up, 0..pi rad
        State state = UPRIGHT;
        bool usable = false;            // roll / pitch meaningful (tilt <= USABLE_TILT)
        float roll = 0, pitch = 0;      // rad, see above
        float rollRate = 0, pitchRate = 0, yawRate = 0;   // rad/s about the body's axes, yaw > 0 = to the left
    };

    /** The level reference: the rotation taking the up vector measured on a level floor to (0, 0, 1) */
    struct Level{
        bool valid = false;
        float up[3] = {0, 0, 1};        // as measured lying level (stored, NVS)
        float m[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    };

    /** The shortest rotation taking unit `from` to (0, 0, 1) (Rodrigues); from straight down: about X */
    inline Level levelFrom(const float* from){
        Level l;
        float n = sqrtf(from[0] * from[0] + from[1] * from[1] + from[2] * from[2]);
        if(!(n > 0.5f)){
            return l;   // not a reading
        }
        float u[3] = {from[0] / n, from[1] / n, from[2] / n};
        l.valid = true;
        l.up[0] = u[0];
        l.up[1] = u[1];
        l.up[2] = u[2];
        // axis k = u x z = (u1, -u0, 0), sin = |k|, cos = u2
        float kx = u[1], ky = -u[0];
        float s = sqrtf(kx * kx + ky * ky), c = u[2];
        if(s < 1e-6f){
            if(c < 0){   // upside down: 180 deg about X
                l.m[1][1] = -1;
                l.m[2][2] = -1;
            }
            return l;
        }
        kx /= s;
        ky /= s;
        float t = 1 - c;
        // R = c I + s [k]x + t k k^T, k = (kx, ky, 0)
        l.m[0][0] = c + t * kx * kx;  l.m[0][1] = t * kx * ky;      l.m[0][2] = s * ky;
        l.m[1][0] = t * kx * ky;      l.m[1][1] = c + t * ky * ky;  l.m[1][2] = -s * kx;
        l.m[2][0] = -s * ky;          l.m[2][1] = s * kx;           l.m[2][2] = c;
        return l;
    }

    inline void apply(const float m[3][3], const float* in, float* out){
        float a = in[0], b = in[1], c = in[2];
        for(int r = 0; r < 3; r++){
            out[r] = m[r][0] * a + m[r][1] * b + m[r][2] * c;
        }
    }

    /** body = mount * sensor */
    inline void rotate(const int8_t mount[3][3], const float* sensor, float* body){
        for(int r = 0; r < 3; r++){
            body[r] = mount[r][0] * sensor[0] + mount[r][1] * sensor[1] + mount[r][2] * sensor[2];
        }
    }

    /** Tilt, state, roll / pitch of a unit up vector in the body frame */
    inline void describe(Body& b){
        const float* u = b.up;
        float z = u[2] < -1 ? -1 : u[2] > 1 ? 1 : u[2];
        b.tilt = acosf(z);
        b.state = b.tilt > UPSIDE_DOWN_TILT ? UPSIDE_DOWN : b.tilt > TIPPED_TILT ? TIPPED : UPRIGHT;
        b.usable = b.tilt <= USABLE_TILT;
        // the up vector of a body tilted by roll, then pitch: (-sin r cos p, sin p, cos r cos p)
        b.roll = atan2f(-u[0], u[2]);
        b.pitch = atan2f(u[1], sqrtf(u[0] * u[0] + u[2] * u[2]));
    }

    /**
     * @param up the up direction in the sensor frame (the DMP's "gravity": (0, 0, 1) lying flat), any length
     * @param gyroDeg rotation about the sensor's axes, deg/s (right handed)
     * @param level the level reference, nullptr / not valid = none
     */
    inline Body toBody(const int8_t mount[3][3], const float* up, const float* gyroDeg, uint32_t ms,
                       const Level* level = nullptr){
        float u[3], w[3];
        rotate(mount, up, u);
        rotate(mount, gyroDeg, w);
        if(level != nullptr && level->valid){
            apply(level->m, u, u);
            apply(level->m, w, w);
        }
        Body b;
        float n = sqrtf(u[0] * u[0] + u[1] * u[1] + u[2] * u[2]);
        if(!(n > 0.5f)){
            return b;   // not valid
        }
        b.valid = true;
        b.ms = ms;
        b.up[0] = u[0] / n;
        b.up[1] = u[1] / n;
        b.up[2] = u[2] / n;
        describe(b);
        const float toRad = 3.14159265f / 180.0f;
        b.pitchRate = w[0] * toRad;   // about +X: the front up
        b.rollRate = w[1] * toRad;    // about +Y: the right side down
        b.yawRate = w[2] * toRad;
        return b;
    }
}

#endif
