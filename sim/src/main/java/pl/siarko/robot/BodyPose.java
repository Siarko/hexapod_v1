package pl.siarko.robot;

/**
 * Position of the body in the world: x/y on the ground, z = height of the body (coxa plane)
 * above the ground, yaw = rotation around the vertical axis. mm / radians.
 */
public final class BodyPose {

    public float x, y, z, yaw;

    public BodyPose set(float x, float y, float z, float yaw) {
        this.x = x;
        this.y = y;
        this.z = z;
        this.yaw = yaw;
        return this;
    }

    public BodyPose set(BodyPose other) {
        return set(other.x, other.y, other.z, other.yaw);
    }

    @Override
    public String toString() {
        return "BodyPose{x=" + x + ", y=" + y + ", z=" + z + ", yaw=" + yaw + '}';
    }
}
