package pl.siarko.robot;

/**
 * Position of the body in the world: x/y on the ground, z = height of the body (coxa plane)
 * above the ground, yaw = rotation around the vertical axis. mm / radians.
 */
public final class BodyPose {

    public float x, y, z, yaw;
    /**
     * Body tilt, rad (Frames: body -> world = roll, then pitch, then yaw): roll about the body's forward
     * axis (y, > 0 = the right side down), pitch about its sideways axis (x, > 0 = the front up)
     */
    public float roll, pitch;

    /** A level body (no roll / pitch) */
    public BodyPose set(float x, float y, float z, float yaw) {
        return set(x, y, z, yaw, 0, 0);
    }

    public BodyPose set(float x, float y, float z, float yaw, float roll, float pitch) {
        this.x = x;
        this.y = y;
        this.z = z;
        this.yaw = yaw;
        this.roll = roll;
        this.pitch = pitch;
        return this;
    }

    public BodyPose set(BodyPose other) {
        return set(other.x, other.y, other.z, other.yaw, other.roll, other.pitch);
    }

    /**
     * This pose = from + (to - from) * t; the yaw along the shorter way round
     * @param t 0 = from, 1 = to
     */
    public BodyPose interpolate(BodyPose from, BodyPose to, float t) {
        float yawStep = to.yaw - from.yaw;
        yawStep -= (float) (2 * Math.PI) * Math.round(yawStep / (2 * Math.PI));
        return set(from.x + (to.x - from.x) * t, from.y + (to.y - from.y) * t, from.z + (to.z - from.z) * t,
                from.yaw + yawStep * t, from.roll + (to.roll - from.roll) * t, from.pitch + (to.pitch - from.pitch) * t);
    }

    public boolean isLevel() {
        return roll == 0 && pitch == 0;
    }

    @Override
    public String toString() {
        return "BodyPose{x=" + x + ", y=" + y + ", z=" + z + ", yaw=" + yaw + ", roll=" + roll + ", pitch=" + pitch + '}';
    }
}
