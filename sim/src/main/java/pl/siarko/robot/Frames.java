package pl.siarko.robot;

/**
 * Transformations between coordinate frames. All take the input as separate floats and write to out[0..2],
 * so they don't allocate.
 *
 * world - fixed to the ground, z = 0 is the floor
 * level - origin at the body center (coxa plane), rotated by pose.yaw only: the body without its tilt, the floor
 *         at z = -pose.z (the gait planner plans in it)
 * body  - origin at the body center (coxa plane), rotated by pose.roll, then pose.pitch, then pose.yaw (a level
 *         body - roll = pitch = 0 - takes the same arithmetic as before the tilt existed)
 * leg   - origin at the coxa axis, rotated by mount.frameAngle (see LegKinematics)
 */
public final class Frames {

    private Frames() {
    }

    public static void worldToBody(BodyPose pose, float x, float y, float z, float[] out) {
        worldToLevel(pose, x, y, z, out);
        if (pose.isLevel()) {
            return;
        }
        levelToBody((float) Math.cos(pose.roll), (float) Math.sin(pose.roll),
                (float) Math.cos(pose.pitch), (float) Math.sin(pose.pitch), out[0], out[1], out[2], out);
    }

    public static void bodyToWorld(BodyPose pose, float x, float y, float z, float[] out) {
        if (!pose.isLevel()) {
            bodyToLevel((float) Math.cos(pose.roll), (float) Math.sin(pose.roll),
                    (float) Math.cos(pose.pitch), (float) Math.sin(pose.pitch), x, y, z, out);
            x = out[0];
            y = out[1];
            z = out[2];
        }
        levelToWorld(pose, x, y, z, out);
    }

    /** World -> the level body frame: the body's position, height and yaw, without its tilt */
    public static void worldToLevel(BodyPose pose, float x, float y, float z, float[] out) {
        float dx = x - pose.x;
        float dy = y - pose.y;
        float cos = (float) Math.cos(-pose.yaw);
        float sin = (float) Math.sin(-pose.yaw);
        out[0] = dx * cos - dy * sin;
        out[1] = dx * sin + dy * cos;
        out[2] = z - pose.z;
    }

    public static void levelToWorld(BodyPose pose, float x, float y, float z, float[] out) {
        float cos = (float) Math.cos(pose.yaw);
        float sin = (float) Math.sin(pose.yaw);
        out[0] = x * cos - y * sin + pose.x;
        out[1] = x * sin + y * cos + pose.y;
        out[2] = z + pose.z;
    }

    /**
     * Level body frame -> body frame: undo the pitch (about x), then the roll (about y), given their cosines and
     * sines (callers that do it often keep them)
     */
    public static void levelToBody(float cr, float sr, float cp, float sp, float x, float y, float z, float[] out) {
        float py = y * cp + z * sp;
        float pz = -y * sp + z * cp;
        out[0] = x * cr - pz * sr;
        out[1] = py;
        out[2] = x * sr + pz * cr;
    }

    /** Body frame -> level body frame: roll (about y), then pitch (about x) */
    public static void bodyToLevel(float cr, float sr, float cp, float sp, float x, float y, float z, float[] out) {
        float rx = x * cr + z * sr;
        float rz = -x * sr + z * cr;
        out[0] = rx;
        out[1] = y * cp - rz * sp;
        out[2] = y * sp + rz * cp;
    }

    public static void bodyToLeg(LegMount mount, float x, float y, float z, float[] out) {
        float dx = x - mount.x;
        float dy = y - mount.y;
        float cos = (float) Math.cos(-mount.frameAngle);
        float sin = (float) Math.sin(-mount.frameAngle);
        out[0] = dx * cos - dy * sin;
        out[1] = dx * sin + dy * cos;
        out[2] = z - mount.z;
    }

    public static void legToBody(LegMount mount, float x, float y, float z, float[] out) {
        float cos = (float) Math.cos(mount.frameAngle);
        float sin = (float) Math.sin(mount.frameAngle);
        out[0] = x * cos - y * sin + mount.x;
        out[1] = x * sin + y * cos + mount.y;
        out[2] = z + mount.z;
    }

    public static void worldToLeg(BodyPose pose, LegMount mount, float x, float y, float z, float[] out) {
        worldToBody(pose, x, y, z, out);
        bodyToLeg(mount, out[0], out[1], out[2], out);
    }

    public static void legToWorld(BodyPose pose, LegMount mount, float x, float y, float z, float[] out) {
        legToBody(mount, x, y, z, out);
        bodyToWorld(pose, out[0], out[1], out[2], out);
    }
}
