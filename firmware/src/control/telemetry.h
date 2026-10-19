#ifndef TELEMETRY_H2S_H
#define TELEMETRY_H2S_H

#include <stdint.h>
#include <stdio.h>
#include <math.h>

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
        /** Bit i = planner leg i was commanded this tick (the start poses legs one by one) */
        uint8_t driven = 0;
        /** Body pose in the world: x, y, z (height) mm, yaw rad */
        float pose[4] = {};
        /** Planned geometric joint angles, planner legs in order, coxa / femur / tibia each, rad */
        float joints[TELEMETRY_LEGS * 3] = {};
    };

    /**
     * {"type":"telemetry","data":{"dropped":N,"samples":[[ms,swinging,driven,x,y,z,yaw,j0..j17],...]}}
     * x, y, z in 0.1 mm, yaw in 0.001 rad, joints in 0.1 deg (integers). dropped: samples lost since boot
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
        const float TENTH_DEGREE = (float)(1800 / M_PI);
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
            if(!add(snprintf(out + n, size - n, "]"))){
                return 0;
            }
        }
        if(!add(snprintf(out + n, size - n, "]}}"))){
            return 0;
        }
        return (int)n;
    }
}

#endif
