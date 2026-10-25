package pl.siarko.robot.gait;

import pl.siarko.robot.BodyPose;
import pl.siarko.robot.Frames;

/**
 * Static stability: the support polygon of the feet on the ground and the centre of mass (the body origin, moved
 * downhill on a slope - GaitPlanner.centreOfMass) inside it with a margin - now, without a leg about to lift, and where the command takes the body by the end of a swing.
 *
 * Part of GaitPlanner (its phases, feet and command); C++: gait/stability.h.
 */
final class Stability {

    /** On four legs the body shifts this much further than minStabilityMargin needs before a lift, mm */
    static final float SWAY_EXTRA = 3;

    private final GaitPlanner planner;
    private final GaitConfig config;
    private final int legCount;
    /** The stance feet's polygon (support()) - isFeasible compares candidate poses against it */
    private final SupportPolygon support;
    /** isStableWithout / swayNeed: the polygon without a leg */
    private final SupportPolygon without;
    // --- scratch ---
    private final float[] landing = new float[3];
    private final float[] com = new float[2];

    Stability(GaitPlanner planner, GaitConfig config, int legCount) {
        this.planner = planner;
        this.config = config;
        this.legCount = legCount;
        this.support = new SupportPolygon(legCount);
        this.without = new SupportPolygon(legCount);
    }

    /** The support polygon of the stance feet now (world frame), built anew */
    SupportPolygon support() {
        support.clear();
        for (int i = 0; i < legCount; i++) {
            if (planner.phase[i] == GaitPlanner.Phase.STANCE) {
                support.add(planner.footWorld[i][0], planner.footWorld[i][1]);
            }
        }
        support.build();
        return support;
    }

    /** Distance of the centre of mass from the edge of the support polygon now, mm (negative = falling) */
    float margin() {
        planner.centreOfMass(planner.getPose(), com);
        return support().margin(com[0], com[1]);
    }

    /** The stability margin in force: quadStabilityMargin with legs raised, else minStabilityMargin, mm */
    float required() {
        return planner.hasRaisedLegs() ? config.quadStabilityMargin : config.minStabilityMargin;
    }

    /** The other stance feet keep the centre of mass inside with the required margin, now and when leg `lifted` lands */
    boolean isStableWithout(int lifted) {
        BodyPose pose = planner.getPose();
        without.clear();
        for (int i = 0; i < legCount; i++) {
            if (i != lifted && planner.phase[i] == GaitPlanner.Phase.STANCE) {
                without.add(planner.footWorld[i][0], planner.footWorld[i][1]);
            }
        }
        without.build();
        planner.centreOfMass(pose, com);
        if (without.margin(com[0], com[1]) < required()) {
            return false;
        }
        // Where the centre of mass will be when the leg lands
        float cos = (float) Math.cos(pose.yaw);
        float sin = (float) Math.sin(pose.yaw);
        float dx = planner.commandVx * config.swingDuration;
        float dy = planner.commandVy * config.swingDuration;
        return without.margin(com[0] + dx * cos - dy * sin, com[1] + dx * sin + dy * cos) >= required();
    }

    /**
     * On four legs: how far the body must shift before leg `lifted` can be lifted (<= 0: none) - the centre of mass,
     * now and where the command takes it by the end of a swing (isStableWithout checks there too), SWAY_EXTRA more
     * than minStabilityMargin inside the other three's triangle (a swing leg: where it lands).
     *
     * @param direction out: the direction of the shift (world frame, unit), away from the triangle's edge closest to it
     */
    float swayNeed(int lifted, float[] direction) {
        BodyPose pose = planner.getPose();
        without.clear();
        for (int i = 0; i < legCount; i++) {
            if (i != lifted && planner.phase[i] == GaitPlanner.Phase.STANCE) {
                without.add(planner.footWorld[i][0], planner.footWorld[i][1]);
            } else if (i != lifted && planner.phase[i] == GaitPlanner.Phase.SWING) {
                // where it lands
                float[] target = planner.getSwingTarget(i);
                Frames.levelToWorld(pose, target[0], target[1], 0, landing);
                without.add(landing[0], landing[1]);
            }
        }
        without.build();
        int hull = without.getHullSize();
        if (hull < 3) {
            return Float.POSITIVE_INFINITY;
        }
        planner.centreOfMass(pose, com);
        float cos = (float) Math.cos(pose.yaw), sin = (float) Math.sin(pose.yaw);
        float qx = com[0] + (planner.commandVx * cos - planner.commandVy * sin) * config.swingDuration;
        float qy = com[1] + (planner.commandVx * sin + planner.commandVy * cos) * config.swingDuration;
        float worst = Float.POSITIVE_INFINITY;
        for (int e = 0; e < hull; e++) {
            float ax = without.getHullX(e), ay = without.getHullY(e);
            float ex = without.getHullX((e + 1) % hull) - ax, ey = without.getHullY((e + 1) % hull) - ay;
            float length = (float) Math.sqrt(ex * ex + ey * ey);
            if (length == 0) {
                continue;
            }
            // counter-clockwise hull: inside on the left, the inward normal (-ey, ex)
            float distance = Math.min((ex * (com[1] - ay) - ey * (com[0] - ax)) / length,
                    (ex * (qy - ay) - ey * (qx - ax)) / length);
            if (distance < worst) {
                worst = distance;
                direction[0] = -ey / length;
                direction[1] = ex / length;
            }
        }
        return required() + SWAY_EXTRA - worst;
    }
}
