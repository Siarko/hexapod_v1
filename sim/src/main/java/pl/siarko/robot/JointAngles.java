package pl.siarko.robot;

/**
 * Geometric joint angles of one leg, in radians.
 * coxa  - rotation around the vertical axis (0 = along leg frame +X)
 * femur - elevation of the femur (0 = horizontal, positive = down)
 * tibia - knee bend relative to a straight femur-tibia line (positive = foot towards the body/down)
 */
public final class JointAngles {

    public float coxa, femur, tibia;

    public JointAngles set(float coxa, float femur, float tibia) {
        this.coxa = coxa;
        this.femur = femur;
        this.tibia = tibia;
        return this;
    }

    @Override
    public String toString() {
        return "JointAngles{coxa=" + coxa + ", femur=" + femur + ", tibia=" + tibia + '}';
    }
}
