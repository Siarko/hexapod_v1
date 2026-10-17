package pl.siarko.robot.gait;

import pl.siarko.robot.Frames;
import pl.siarko.robot.JointAngles;
import pl.siarko.robot.LegKinematics;
import pl.siarko.robot.LegMount;

/**
 * Distance between two legs seen from above.
 *
 * Coxa, femur and tibia always lie in one vertical plane, so from above a leg is a line segment from
 * its coxa axis outwards - to the foot, or to the knee when the knee sticks out further than the foot.
 * Two legs collide when their segments come closer than the width of a leg.
 *
 * Conservative: ignores height, so a leg passing above another one still counts as a collision.
 * No allocations after construction.
 */
public final class LegClearance {

    private final LegKinematics kinematics;
    private final float coxaLength;
    private final float femurLength;
    private final JointAngles angles = new JointAngles();
    private final float[] point = new float[3];
    private final float[] endA = new float[2];
    private final float[] endB = new float[2];

    public LegClearance(LegKinematics kinematics, float coxaLength, float femurLength) {
        this.kinematics = kinematics;
        this.coxaLength = coxaLength;
        this.femurLength = femurLength;
    }

    /**
     * Distance between the top view segments of two legs, feet given in the body frame
     */
    public float distance(LegMount a, float ax, float ay, float az, LegMount b, float bx, float by, float bz) {
        segmentEnd(a, ax, ay, az, endA);
        segmentEnd(b, bx, by, bz, endB);
        return segmentDistance(a.x, a.y, endA[0], endA[1], b.x, b.y, endB[0], endB[1]);
    }

    /** Outer end of the leg's top view segment, body frame */
    private void segmentEnd(LegMount mount, float x, float y, float z, float[] out) {
        Frames.bodyToLeg(mount, x, y, z, point);
        float footRadial = (float) Math.sqrt(point[0] * point[0] + point[1] * point[1]);
        float extent = footRadial;
        if (kinematics.inverse(point[0], point[1], point[2], angles)) {
            extent = Math.max(footRadial, coxaLength + femurLength * (float) Math.cos(angles.femur));
        }
        if (footRadial < 1e-6f) {
            out[0] = mount.x;
            out[1] = mount.y;
            return;
        }
        // direction from the coxa axis towards the foot, in the body frame
        float dx = x - mount.x;
        float dy = y - mount.y;
        float length = (float) Math.sqrt(dx * dx + dy * dy);
        out[0] = mount.x + dx / length * extent;
        out[1] = mount.y + dy / length * extent;
    }

    static float segmentDistance(float ax, float ay, float bx, float by, float cx, float cy, float dx, float dy) {
        if (segmentsIntersect(ax, ay, bx, by, cx, cy, dx, dy)) {
            return 0;
        }
        return Math.min(
                Math.min(pointSegmentDistance(ax, ay, cx, cy, dx, dy), pointSegmentDistance(bx, by, cx, cy, dx, dy)),
                Math.min(pointSegmentDistance(cx, cy, ax, ay, bx, by), pointSegmentDistance(dx, dy, ax, ay, bx, by)));
    }

    private static float pointSegmentDistance(float px, float py, float ax, float ay, float bx, float by) {
        float ex = bx - ax, ey = by - ay;
        float lengthSq = ex * ex + ey * ey;
        float t = lengthSq == 0 ? 0 : Math.max(0, Math.min(1, ((px - ax) * ex + (py - ay) * ey) / lengthSq));
        float qx = ax + ex * t - px, qy = ay + ey * t - py;
        return (float) Math.sqrt(qx * qx + qy * qy);
    }

    private static boolean segmentsIntersect(float ax, float ay, float bx, float by, float cx, float cy, float dx, float dy) {
        float d1 = cross(cx, cy, dx, dy, ax, ay);
        float d2 = cross(cx, cy, dx, dy, bx, by);
        float d3 = cross(ax, ay, bx, by, cx, cy);
        float d4 = cross(ax, ay, bx, by, dx, dy);
        return ((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) && ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0));
    }

    private static float cross(float ox, float oy, float ax, float ay, float bx, float by) {
        return (ax - ox) * (by - oy) - (ay - oy) * (bx - ox);
    }
}
