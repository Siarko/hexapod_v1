package pl.siarko.robot;

/**
 * Where a leg is attached to the body and how its local frame is oriented.
 * All lengths in mm, angles in radians, body frame: x/y horizontal, z up.
 */
public final class LegMount {

    /** Coxa joint axis position in the body frame */
    public final float x, y, z;

    /** Rotation of the leg's local frame around body Z (0 = leg frame +X equals body +X) */
    public final float frameAngle;

    /** Angle in the leg frame around which the coxa servo range is centered */
    public final float coxaCenter;

    public LegMount(float x, float y, float z, float frameAngle, float coxaCenter) {
        this.x = x;
        this.y = y;
        this.z = z;
        this.frameAngle = frameAngle;
        this.coxaCenter = coxaCenter;
    }

    /** Direction the leg points to when the coxa servo is centered, in the body frame */
    public float neutralHeading() {
        return frameAngle + coxaCenter;
    }
}
