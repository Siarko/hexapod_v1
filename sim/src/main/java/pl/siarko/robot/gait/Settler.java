package pl.siarko.robot.gait;

/**
 * Standing still (and in the posture transitions' stepping steps): feet away from their neutral points step back
 * there, the furthest first, under the same rules as walking - on four legs one at a time with the body shifted
 * before each, then the body back.
 *
 * Part of GaitPlanner (its phases, feet, neutral points, stability, swings, body shift); C++: gait/settler.h.
 */
final class Settler {

    /** Settling (and posture) steps are this much lower than walking steps, but at least settleStepHeight, mm */
    private static final float STEP_LOWER = 5;

    /** The offset of the leg that blocks levelling (tiltBlockingLeg): it goes first */
    private static final float FIRST = Float.MAX_VALUE;

    private final GaitPlanner planner;
    private final GaitConfig config;
    private final int legCount;
    // --- scratch ---
    /** Legs already judged */
    private final boolean[] considered;
    private final float[] point2 = new float[3];
    private final float[] nextSwing = new float[3];

    Settler(GaitPlanner planner, GaitConfig config, int legCount) {
        this.planner = planner;
        this.config = config;
        this.legCount = legCount;
        this.considered = new boolean[legCount];
    }

    /**
     * Standing still: feet away from their neutral points step back there, the furthest first, under
     * the same rules as walking (no neighbour in the air, the rest keeps the centre of mass inside the
     * support polygon, foothold clear of the neighbours). The body does not move.
     */
    void settle() {
        if (planner.hasRaisedLegs() || planner.postures.posture == GaitPlanner.Posture.RAISING_LEGS) {
            settleShifting();
            return;
        }
        int stanceCount = 0;
        for (int i = 0; i < legCount; i++) {
            considered[i] = planner.phase[i] != GaitPlanner.Phase.STANCE;
            if (planner.phase[i] == GaitPlanner.Phase.STANCE) {
                stanceCount++;
            }
        }
        while (stanceCount > GaitPlanner.MIN_STANCE_LEGS) {
            int best = -1;
            float bestOffset = planner.heightSpeed != 0 ? config.movingSettleTolerance : config.settleTolerance;
            for (int i = 0; i < legCount; i++) {
                if (!considered[i]) {
                    float offset = i == planner.tiltBlockingLeg ? FIRST : planner.neutralOffset(i);
                    if (offset > bestOffset) {
                        best = i;
                        bestOffset = offset;
                    }
                }
            }
            if (best < 0) {
                break;
            }
            considered[best] = true;
            if (planner.phase[planner.nextLeg(best)] == GaitPlanner.Phase.SWING || planner.phase[planner.previousLeg(best)] == GaitPlanner.Phase.SWING
                    || !planner.stability.isStableWithout(best)) {
                continue;
            }
            planner.neutralPoint(best, nextSwing);
            if (!planner.swingLegs.isFootholdClear(best, nextSwing)) {
                continue;
            }
            planner.swings[best].target[0] = nextSwing[0];
            planner.swings[best].target[1] = nextSwing[1];
            planner.swings[best].target[2] = nextSwing[2];
            planner.swingLegs.start(best, duration(), stepHeight());
            stanceCount--;
        }
    }

    /**
     * settle on four legs (and on six into the quadruped stance): lifting a leg may need the body shifted towards
     * the others first (on four the other three's triangle has the middle on its edge). The feet are judged against
     * their neutral points moved by those shifts (bodyShift: the body is that far from where it was, so the feet
     * belong that much the other way) - one leg at a time, the body shifting before it when needed. When every foot
     * is in place, the body moves back - then each foot is at its neutral point.
     */
    private void settleShifting() {
        int count = 0;
        for (int i = 0; i < legCount; i++) {
            if (planner.phase[i] == GaitPlanner.Phase.RAISED) {
                continue;
            }
            if (planner.phase[i] != GaitPlanner.Phase.STANCE) {
                return;     // one leg in the air at a time
            }
            count++;
        }
        if (count < Crawl.LEGS) {
            return;
        }
        int best = -1;
        float bestOffset = planner.heightSpeed != 0 ? config.movingSettleTolerance : config.settleTolerance;
        for (int i = 0; i < legCount; i++) {
            if (planner.phase[i] != GaitPlanner.Phase.STANCE) {
                continue;
            }
            planner.neutralPoint(i, point2);
            float offset = i == planner.tiltBlockingLeg ? FIRST
                    : (float) Math.hypot(planner.footBody[i][0] - point2[0] + planner.bodyShiftX, planner.footBody[i][1] - point2[1] + planner.bodyShiftY);
            if (offset > bestOffset) {
                best = i;
                bestOffset = offset;
            }
        }
        if (best < 0) {
            // the feet in place: the body back (world frame)
            float cos = (float) Math.cos(planner.getPose().yaw), sin = (float) Math.sin(planner.getPose().yaw);
            planner.shiftBody(-planner.bodyShiftX * cos + planner.bodyShiftY * sin, -planner.bodyShiftX * sin - planner.bodyShiftY * cos, planner.lastDt);
            return;
        }
        if (!planner.stability.isStableWithout(best)) {
            planner.shiftBodyTowardsSupportWithout(best, planner.lastDt);
            return;
        }
        planner.neutralPoint(best, nextSwing);
        nextSwing[0] -= planner.bodyShiftX;
        nextSwing[1] -= planner.bodyShiftY;
        if (!planner.swingLegs.isFootholdClear(best, nextSwing)) {
            return;
        }
        planner.swings[best].target[0] = nextSwing[0];
        planner.swings[best].target[1] = nextSwing[1];
        planner.swings[best].target[2] = nextSwing[2];
        planner.swingLegs.start(best, duration(), stepHeight());
    }

    /** Settling steps standing (slow - nothing is in a hurry) or in a posture transition (as walking steps) */
    private float duration() {
        return planner.postures.posture == GaitPlanner.Posture.STANDING ? config.settleSwingDuration : config.postureSwingDuration;
    }

    /** Settling (and posture) steps are lower than walking steps, but at least settleStepHeight */
    private float stepHeight() {
        return Math.max(config.settleStepHeight, config.stepHeight - STEP_LOWER);
    }
}
