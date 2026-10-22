#ifndef GAIT_DANCE_H2S_H
#define GAIT_DANCE_H2S_H

#include "gaitPlanner.h"
#include "gaitMath.h"

namespace Gait {

    /**
     * Dance on four legs - port of pl.siarko.robot.gait.Dance (keep both in sync; the native test test_gait replays
     * it from the Java traces). The raised front legs wave to the beat and the body bobs, the remote tilts the body
     * and the tilt adds to the moves - the claw on the lowered side goes higher (user 2026-10-22: "a bit like crab
     * rave"). Per beat: the claws go up one after the other (one wave every two beats, the left one first), snap the
     * knee on every beat, sway sideways together with the wave; the body dips on every beat.
     */
    class Dance{
    public:
        /** Tempo range of the remote's slider, beats per minute */
        static constexpr float MIN_BPM = 60, MAX_BPM = 160;

        /** Start from the first beat */
        void restart(){ beats = 0; }

        /**
         * Next tick: the raised legs' offsets and the body's bob for the tempo and the body's tilt.
         * @param roll body roll as a share of the planner's largest tilt, -1..1 (+ = the right side down)
         */
        void tick(GaitPlanner& planner, const LegMount* legs, float dt, float bpm, float roll){
            bpm = GaitMath::maxf(MIN_BPM, GaitMath::minf(MAX_BPM, bpm));
            beats += dt * bpm / 60;
            float wave = (float)GaitMath::sin(M_PI * beats);          // one wave every two beats
            float beat = (float)GaitMath::cos(2 * M_PI * beats);      // 1 on every beat
            float offset[3];
            for(int i = 0; i < planner.getLegCount(); i++){
                if(planner.getPhase(i) != GaitPlanner::RAISED){
                    continue;
                }
                offsets(legs[i].x < 0, wave, beat, roll, offset);
                planner.setRaisedOffset(i, offset[0], offset[1], offset[2]);
            }
            planner.setHeightBob(-BOB * (0.5f + 0.5f * beat));
        }

        /** Stop: everything back to the plain raised pose and height */
        static void stop(GaitPlanner& planner){
            for(int i = 0; i < planner.getLegCount(); i++){
                planner.setRaisedOffset(i, 0, 0, 0);
            }
            planner.setHeightBob(0);
        }

        /** Offsets (coxa, femur, tibia; rad) of the left / right claw - femur up is negative */
        static void offsets(bool left, float wave, float beat, float roll, float* out){
            float up = left ? wave : -wave;                            // -1..1, the left claw first
            float lean = left ? GaitMath::maxf(0, -roll) : GaitMath::maxf(0, roll);
            out[0] = SWAY * wave;
            out[1] = -WAVE * up - LEAN * lean;
            out[2] = SNAP * beat * (left ? 1 : -1);
        }

    private:
        /**
         * Claw wave: up and down around the raised pose (rad, each way - the robot's front femurs go ~58 deg up at
         * most, the raised pose is 45), extra rise of the claw on the side the body leans to (rad, at full tilt)
         */
        static constexpr float WAVE = (float)(15 * (M_PI / 180));
        static constexpr float LEAN = (float)(15 * (M_PI / 180));
        /** Knee snap on every beat, rad */
        static constexpr float SNAP = (float)(12 * (M_PI / 180));
        /** Sideways sway of both claws with the wave, rad */
        static constexpr float SWAY = (float)(10 * (M_PI / 180));
        /** How deep the body dips on every beat, mm */
        static constexpr float BOB = 8;

        float beats = 0;
    };
}

#endif
