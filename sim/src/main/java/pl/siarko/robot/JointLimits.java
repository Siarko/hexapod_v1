package pl.siarko.robot;

/**
 * Servo travel of one leg in geometric joint angles (leg frame): each joint must stay within center +- half (rad;
 * coxa, femur, tibia). The simulator's model is symmetric (simulator); on the robot they come from the calibration
 * (the firmware sends them - see docs/firmware.md). C++: JointLimits in gait/legKinematics.h.
 */
public final class JointLimits {
    /** coxa, femur, tibia */
    public final float[] center = new float[3];
    public final float[] half = new float[3];

    public JointLimits set(float coxaCenter, float femurCenter, float tibiaCenter, float coxaHalf, float femurHalf, float tibiaHalf) {
        center[0] = coxaCenter;
        center[1] = femurCenter;
        center[2] = tibiaCenter;
        half[0] = coxaHalf;
        half[1] = femurHalf;
        half[2] = tibiaHalf;
        return this;
    }

    public JointLimits set(JointLimits other) {
        System.arraycopy(other.center, 0, center, 0, 3);
        System.arraycopy(other.half, 0, half, 0, 3);
        return this;
    }

    /** The simulator's model: every servo SERVO_RANGE wide around coxaCenter / level femur / TIBIA_ANGLE_OFFSET */
    public static JointLimits simulator(LegMount mount) {
        float half = RobotGeometry.SERVO_RANGE / 2;
        return new JointLimits().set(mount.coxaCenter, 0.0f, RobotGeometry.TIBIA_ANGLE_OFFSET, half, half, half);
    }

    /** simulator() for every leg */
    public static JointLimits[] simulator(LegMount[] legs) {
        JointLimits[] limits = new JointLimits[legs.length];
        for (int i = 0; i < legs.length; i++) {
            limits[i] = simulator(legs[i]);
        }
        return limits;
    }

    /** @param margin how far from the limits the angles must stay, radians */
    public boolean contains(JointAngles a, float margin) {
        return isWithin(a.coxa - center[0], half[0] - margin)
                && isWithin(a.femur - center[1], half[1] - margin)
                && isWithin(a.tibia - center[2], half[2] - margin);
    }

    /** The angle of joint j (0 coxa, 1 femur, 2 tibia) moved into the travel, `margin` inside its ends */
    public float clamp(int j, float angle, float margin) {
        float h = half[j] - margin;
        return Math.max(center[j] - h, Math.min(center[j] + h, angle));
    }

    private static boolean isWithin(float offsetFromCenter, float half) {
        return offsetFromCenter > -half && offsetFromCenter < half;
    }
}
