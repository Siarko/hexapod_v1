package pl.siarko.robot.gait;

import pl.siarko.robot.LegMount;

/**
 * Dance on four legs (user 2026-10-22: "a bit like crab rave"): the raised front legs wave to the beat and the body
 * bobs, the remote tilts the body (roll / pitch) and the tilt adds to the moves - the claw on the lowered side goes
 * higher. Plain functions of the time and the tempo, fed to GaitPlanner.setRaisedOffset / setHeightBob by the
 * driver (simulator FreeGait, firmware GaitDriver - keep both in sync). Allocation free.
 *
 * Per beat (phase = beats since the start): the claws go up one after the other (one wave every two beats, the
 * left one first), snap the knee on every beat, sway sideways together with the wave; the body dips on every beat.
 */
public final class Dance {

    /** Tempo range of the remote's slider, beats per minute */
    public static final float MIN_BPM = 60, MAX_BPM = 160;
    /**
     * Claw wave: up and down around the raised pose (rad, each way - the robot's front femurs go ~58 deg up at most,
     * the raised pose is 45), extra rise of the claw on the side the body leans to (rad, at full tilt)
     */
    static final float WAVE = (float) Math.toRadians(15);
    static final float LEAN = (float) Math.toRadians(15);
    /** Knee snap on every beat, rad */
    static final float SNAP = (float) Math.toRadians(12);
    /** Sideways sway of both claws with the wave, rad */
    static final float SWAY = (float) Math.toRadians(10);
    /** How deep the body dips on every beat, mm */
    static final float BOB = 8;

    private float beats = 0;
    private final float[] offset = new float[3];

    /** Start from the first beat */
    public void restart() {
        beats = 0;
    }

    /**
     * Next tick: the raised legs' offsets and the body's bob for the tempo and the body's tilt.
     *
     * @param roll  body roll as a share of the planner's largest tilt, -1..1 (+ = the right side down)
     */
    public void tick(GaitPlanner planner, LegMount[] legs, float dt, float bpm, float roll) {
        bpm = Math.max(MIN_BPM, Math.min(MAX_BPM, bpm));
        beats += dt * bpm / 60;
        float wave = (float) Math.sin(Math.PI * beats);          // one wave every two beats
        float beat = (float) Math.cos(2 * Math.PI * beats);      // 1 on every beat
        for (int i = 0; i < planner.getLegCount(); i++) {
            if (planner.getPhase(i) != GaitPlanner.Phase.RAISED) {
                continue;
            }
            offsets(legs[i].x < 0, wave, beat, roll, offset);
            planner.setRaisedOffset(i, offset[0], offset[1], offset[2]);
        }
        planner.setHeightBob(-BOB * (0.5f + 0.5f * beat));
    }

    /** Stop: everything back to the plain raised pose and height */
    public static void stop(GaitPlanner planner) {
        for (int i = 0; i < planner.getLegCount(); i++) {
            planner.setRaisedOffset(i, 0, 0, 0);
        }
        planner.setHeightBob(0);
    }

    /** Offsets (coxa, femur, tibia; rad) of the left / right claw - femur up is negative */
    static void offsets(boolean left, float wave, float beat, float roll, float[] out) {
        float up = left ? wave : -wave;                            // -1..1, the left claw first
        float lean = left ? Math.max(0, -roll) : Math.max(0, roll);
        out[0] = SWAY * wave;
        out[1] = -WAVE * up - LEAN * lean;
        out[2] = SNAP * beat * (left ? 1 : -1);
    }
}
