#ifndef TELEMETRY_H2S_H
#define TELEMETRY_H2S_H

#include <stdint.h>
#include <stdio.h>
#include <math.h>
#include "wireUnits.h"

/*
 * What the gait planner commanded in one control tick, for the simulator (WebSocket "telemetry", only to
 * clients that asked for it). The control loop copies a sample into a queue (no JSON, never blocks); the web
 * task sends a few ticks per message. No Arduino dependencies, unit tested on the host.
 */
namespace Control {

    const int TELEMETRY_LEGS = 6;
    /** The web task sends the queued samples this often, ms (~5 ticks per message) */
    const uint32_t TELEMETRY_PERIOD_MS = 100;
    /** Samples queued between two sends at most - 0.64 s, enough for a slow web task */
    const int TELEMETRY_QUEUE = 32;

    struct TelemetrySample{
        /** millis() of the tick */
        uint32_t ms = 0;
        /** Bit i = planner leg i in the air */
        uint8_t swinging = 0;
        /** Bit i = planner leg i was commanded this tick (a leg the servos can't drive is not) */
        uint8_t driven = 0;
        /** Body pose in the world: x, y, z (height) mm, yaw, roll, pitch rad */
        float pose[6] = {};
        /** Planned geometric joint angles, planner legs in order, coxa / femur / tibia each, rad */
        float joints[TELEMETRY_LEGS * 3] = {};
        /** The IMU's up vector in the body frame (hardware/imu/imuFrame.h); imuValid false: none */
        bool imuValid = false;
        float imuUp[3] = {0, 0, 1};
    };

    /**
     * {"type":"telemetry","data":{"dropped":N,"samples":[[ms,swinging,driven,x,y,z,yaw,j0..j17,roll,pitch],...]}}
     * x, y, z in 0.1 mm, yaw, roll, pitch in 0.001 rad, joints in 0.1 deg (integers). roll / pitch since
     * 2026-10-19 - at the end, older clients read the first 25. Since 2026-10-25 the IMU's up vector in the body frame
     * (x, y, z x 10000) after them when there is a reading (28 fields; firmware 1c0b070 and older: roll, pitch). dropped: samples lost since boot
     * because the queue was full.
     * @return length, 0 if it did not fit into size
     */
    inline int formatTelemetry(char* out, size_t size, const TelemetrySample* samples, int count, uint32_t dropped){
        size_t n = 0;
        // appends, false once out of space
        auto add = [&](int written){
            if(written < 0 || n + written >= size){
                n = size;
                return false;
            }
            n += written;
            return true;
        };
        if(!add(snprintf(out, size, "{\"type\":\"telemetry\",\"data\":{\"dropped\":%u,\"samples\":[", (unsigned)dropped))){
            return 0;
        }
        const float TENTH_DEGREE = WireFormat::TENTHS_PER_RADIAN;
        for(int k = 0; k < count; k++){
            const TelemetrySample& s = samples[k];
            if(!add(snprintf(out + n, size - n, "%s[%u,%u,%u,%ld,%ld,%ld,%ld", k ? "," : "", (unsigned)s.ms,
                             s.swinging, s.driven, lroundf(s.pose[0] * 10), lroundf(s.pose[1] * 10),
                             lroundf(s.pose[2] * 10), lroundf(s.pose[3] * 1000)))){
                return 0;
            }
            for(int j = 0; j < TELEMETRY_LEGS * 3; j++){
                if(!add(snprintf(out + n, size - n, ",%ld", lroundf(s.joints[j] * TENTH_DEGREE)))){
                    return 0;
                }
            }
            if(!add(snprintf(out + n, size - n, ",%ld,%ld", lroundf(s.pose[4] * 1000), lroundf(s.pose[5] * 1000)))){
                return 0;
            }
            if(s.imuValid && !add(snprintf(out + n, size - n, ",%ld,%ld,%ld", lroundf(s.imuUp[0] * 10000),
                                           lroundf(s.imuUp[1] * 10000), lroundf(s.imuUp[2] * 10000)))){
                return 0;
            }
            if(!add(snprintf(out + n, size - n, "]"))){
                return 0;
            }
        }
        if(!add(snprintf(out + n, size - n, "]}}"))){
            return 0;
        }
        return (int)n;
    }

    /** The IMU's up vector while the servos are not driven (no telemetry then - the menu, after a cut) */
    struct ImuSample{
        uint32_t ms = 0;
        float up[3] = {0, 0, 1};
    };

    /** Queued between the control loop and the web task: 0.6 s */
    const int IMU_QUEUE = 32;

    /**
     * {"type":"imu","data":{"samples":[[ms,x,y,z],...]}} - the up vector x 10000, one sample a control tick, sent in
     * batches like the telemetry (2026-10-25: in the menu the simulator had only robotState's 5 a second - the tilt
     * moved in steps). @return length, 0 if it did not fit
     */
    inline int formatImu(char* out, size_t size, const ImuSample* samples, int count){
        int n = snprintf(out, size, "{\"type\":\"imu\",\"data\":{\"samples\":[");
        for(int k = 0; k < count && n > 0 && (size_t)n < size; k++){
            const ImuSample& s = samples[k];
            n += snprintf(out + n, size - n, "%s[%u,%ld,%ld,%ld]", k ? "," : "", (unsigned)s.ms, lroundf(s.up[0] * 10000),
                          lroundf(s.up[1] * 10000), lroundf(s.up[2] * 10000));
        }
        if(n > 0 && (size_t)n < size){
            n += snprintf(out + n, size - n, "]}}");
        }
        return n > 0 && (size_t)n < size ? n : 0;
    }

    /**
     * {"type":"servoLimits","data":{"legs":[[c0,c1,c2,h0,h1,h2],...]}} - the servo travel of the planner legs in
     * order (centre and half of coxa / femur / tibia, geometric angles as in the telemetry, 0.1 deg integers): from
     * the calibration, so a remote plans and poses within the robot's real ranges.
     * @param center, half [leg][joint] rad
     * @return length, 0 if it did not fit into size
     */
    inline int formatServoLimits(char* out, size_t size, const float (*center)[3], const float (*half)[3], int legs){
        const float TENTH_DEGREE = WireFormat::TENTHS_PER_RADIAN;
        int n = snprintf(out, size, "{\"type\":\"servoLimits\",\"data\":{\"legs\":[");
        for(int i = 0; i < legs && n > 0 && (size_t)n < size; i++){
            n += snprintf(out + n, size - n, "%s[%ld,%ld,%ld,%ld,%ld,%ld]", i ? "," : "",
                          lroundf(center[i][0] * TENTH_DEGREE), lroundf(center[i][1] * TENTH_DEGREE),
                          lroundf(center[i][2] * TENTH_DEGREE), lroundf(half[i][0] * TENTH_DEGREE),
                          lroundf(half[i][1] * TENTH_DEGREE), lroundf(half[i][2] * TENTH_DEGREE));
        }
        if(n > 0 && (size_t)n < size){
            n += snprintf(out + n, size - n, "]}}");
        }
        return n > 0 && (size_t)n < size ? n : 0;
    }
}

#endif
