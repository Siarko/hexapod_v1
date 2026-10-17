package pl.siarko.robot;

/**
 * Transformations between coordinate frames. All take the input as separate floats and write to out[0..2],
 * so they don't allocate.
 *
 * world - fixed to the ground, z = 0 is the floor
 * body  - origin at the body center (coxa plane), rotated by pose.yaw
 * leg   - origin at the coxa axis, rotated by mount.frameAngle (see LegKinematics)
 */
public final class Frames {

    private Frames() {
    }

    public static void worldToBody(BodyPose pose, float x, float y, float z, float[] out) {
        float dx = x - pose.x;
        float dy = y - pose.y;
        float cos = (float) Math.cos(-pose.yaw);
        float sin = (float) Math.sin(-pose.yaw);
        out[0] = dx * cos - dy * sin;
        out[1] = dx * sin + dy * cos;
        out[2] = z - pose.z;
    }

    public static void bodyToWorld(BodyPose pose, float x, float y, float z, float[] out) {
        float cos = (float) Math.cos(pose.yaw);
        float sin = (float) Math.sin(pose.yaw);
        out[0] = x * cos - y * sin + pose.x;
        out[1] = x * sin + y * cos + pose.y;
        out[2] = z + pose.z;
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
