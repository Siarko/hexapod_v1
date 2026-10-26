package pl.siarko.robot.gait;

/**
 * Which stance legs step when, on six legs: the most urgent first (the time until a leg runs out of room), never two
 * neighbours in the air, never at the cost of the stability margin. (On four legs: Crawl.)
 *
 * Part of GaitPlanner (its phases, urgency, stability, swings); C++: gait/liftScheduler.h.
 */
final class LiftScheduler {

    private final GaitPlanner planner;
    private final GaitConfig config;
    private final int legCount;
    // --- scratch ---
    /** Each stance leg's time until it runs out of room, s */
    private final float[] urgency;
    private final boolean[] considered;
    /** Urgent legs that wait for a neighbour to land - their other neighbours let them go first */
    private final boolean[] waiting;

    LiftScheduler(GaitPlanner planner, GaitConfig config, int legCount) {
        this.planner = planner;
        this.config = config;
        this.legCount = legCount;
        this.urgency = new float[legCount];
        this.considered = new boolean[legCount];
        this.waiting = new boolean[legCount];
    }

    /**
     * Six legs: stance legs that will soon run out of room are lifted, the most urgent first - if no neighbour is in
     * the air (or waiting for one to land) and the others keep the centre of mass inside with the margin; a leg held
     * back by the stability margin makes the body shift towards the others.
     */
    void liftLegs(float dt) {
        int blockedByStability = -1;
        int stanceCount = 0;
        for (int i = 0; i < legCount; i++) {
            SwingLegs.Swing swing = planner.swings[i];
            if (swing.rest > 0) {
                swing.rest = Math.max(0, swing.rest - dt);
            }
            // a foot just put down (SwingLegs.putDown) rests: its neighbour goes first
            considered[i] = planner.phase[i] != GaitPlanner.Phase.STANCE || swing.rest > 0;
            waiting[i] = false;
            if (planner.phase[i] == GaitPlanner.Phase.STANCE) {
                stanceCount++;
                urgency[i] = planner.urgency(i);
            }
        }
        // Most urgent first; at most one pass over the legs
        while (stanceCount > GaitPlanner.MIN_STANCE_LEGS) {
            int best = -1;
            for (int i = 0; i < legCount; i++) {
                if (!considered[i] && (best < 0 || urgency[i] < urgency[best])) {
                    best = i;
                }
            }
            if (best < 0) {
                break;
            }
            considered[best] = true;
            if (urgency[best] > liftAheadFor(best)) {
                continue; // a less urgent leg with slower steps may still be due
            }
            if (hasSwingingNeighbour(best)) {
                waiting[best] = true;
                continue;
            }
            // A less urgent leg must not take the turn of a waiting neighbour: when the step is shorter
            // than liftAheadTime (fast walking) a leg is due again as soon as it lands, and lifting it
            // again would keep its neighbour waiting forever (seen: one tripod stepping on the spot)
            if (hasWaitingNeighbour(best)) {
                continue;
            }
            if (!planner.stability.isStableWithout(best)) {
                if (blockedByStability < 0) {
                    blockedByStability = best;
                }
                continue;
            }
            if (lift(best)) {
                stanceCount--;
            }
        }
        if (blockedByStability >= 0 && planner.phase[blockedByStability] == GaitPlanner.Phase.STANCE) {
            planner.shiftBodyTowardsSupportWithout(blockedByStability, dt);
        }
    }

    /** Lift stance leg i towards a new foothold (false: no foothold clear of the neighbours) */
    boolean lift(int i) {
        planner.swingLegs.rememberLiftOffset(i);
        // the body waits (blocked): the neighbours won't move as the command says - don't predict them
        if (!planner.swingLegs.chooseFoothold(i, planner.swings[i].target, planner.speedScale > GaitPlanner.BLOCKED_SCALE)) {
            return false;
        }
        planner.swingLegs.start(i, config.swingDuration, config.stepHeight);
        planner.swings[i].lastWalkTime = planner.swings[i].time;
        return true;
    }

    /**
     * liftAheadTime is for swingDuration steps: a leg may wait for a neighbour's whole swing, then needs its
     * own. Legs whose steps take longer (the joint speed limit: high steps, a high body) look ahead as much
     * longer - from their last walking step.
     */
    float liftAheadFor(int i) {
        return config.liftAheadTime * Math.max(1, planner.swings[i].lastWalkTime / config.swingDuration);
    }

    private boolean hasSwingingNeighbour(int i) {
        return planner.phase[planner.nextLeg(i)] == GaitPlanner.Phase.SWING || planner.phase[planner.previousLeg(i)] == GaitPlanner.Phase.SWING;
    }

    private boolean hasWaitingNeighbour(int i) {
        return waiting[planner.nextLeg(i)] || waiting[planner.previousLeg(i)];
    }
}
