package pl.siarko.robot;

/**
 * Inverse/forward kinematics of a single coxa-femur-tibia leg in its own frame
 * (origin at the coxa axis, X along the leg, Z up). Lengths in mm, angles in radians.
 * Allocation free, so it can be called every control tick (and ported to the ESP32 as is).
 */
public final class LegKinematics {

    public static final LegKinematics DEFAULT = new LegKinematics(
            RobotGeometry.COXA_LENGTH, RobotGeometry.FEMUR_LENGTH, RobotGeometry.TIBIA_LENGTH);

    private final float coxa, femur, tibia;

    public LegKinematics(float coxaLength, float femurLength, float tibiaLength) {
        this.coxa = coxaLength;
        this.femur = femurLength;
        this.tibia = tibiaLength;
    }

    public float getCoxa() {
        return coxa;
    }

    public float getFemur() {
        return femur;
    }

    public float getTibia() {
        return tibia;
    }

    /**
     * @return false if the point is out of reach - angles are NaN then
     */
    public boolean inverse(float x, float y, float z, JointAngles out) {
        float coxaAngle = (float) Math.atan2(y, x);
        float horizontal = (float) Math.sqrt(x * x + y * y) - coxa;
        float vertical = -z;
        float gamma = (float) Math.atan2(vertical, horizontal);
        float distanceSq = horizontal * horizontal + vertical * vertical;
        float cosKnee = (distanceSq - femur * femur - tibia * tibia) / (2 * femur * tibia);
        float q2 = (float) -Math.acos(cosKnee);
        float q1 = gamma + (float) Math.atan2(tibia * Math.sin(q2), femur + tibia * Math.cos(q2));
        out.set(coxaAngle, q1, -q2);
        return !Float.isNaN(q1) && !Float.isNaN(q2);
    }

    /**
     * Foot position for given angles, written to out[0..2]
     */
    public void forward(JointAngles angles, float[] out) {
        float reach = (float) (femur * Math.cos(angles.femur) + tibia * Math.cos(angles.femur + angles.tibia)) + coxa;
        out[0] = reach * (float) Math.cos(angles.coxa);
        out[1] = reach * (float) Math.sin(angles.coxa);
        out[2] = (float) -(femur * Math.sin(angles.femur) + tibia * Math.sin(angles.femur + angles.tibia));
    }

    /**
     * Whether the servos can reach these angles. Servo ranges are centered on: coxa - mount.coxaCenter,
     * femur - horizontal, tibia - RobotGeometry.TIBIA_ANGLE_OFFSET.
     */
    public static boolean withinServoLimits(LegMount mount, JointAngles angles) {
        return withinServoLimits(mount, angles, 0);
    }

    /**
     * @param margin how far from the hard limits the angles must stay, radians
     */
    public static boolean withinServoLimits(LegMount mount, JointAngles angles, float margin) {
        float half = RobotGeometry.SERVO_RANGE / 2 - margin;
        return isWithin(angles.coxa - mount.coxaCenter, half)
                && isWithin(angles.femur, half)
                && isWithin(angles.tibia - RobotGeometry.TIBIA_ANGLE_OFFSET, half);
    }

    /**
     * Offset from the centre of a servo range inside +-half. The same form as the firmware port
     * (firmware/src/gait), which has per-leg ranges - keeps both bit-identical.
     */
    private static boolean isWithin(float offsetFromCenter, float half) {
        return offsetFromCenter > -half && offsetFromCenter < half;
    }

    /**
     * Inverse kinematics + servo limits check
     */
    public boolean isReachable(LegMount mount, float x, float y, float z, JointAngles scratch) {
        return isReachable(mount, x, y, z, scratch, 0);
    }

    /**
     * @param margin how far from the hard servo limits the angles must stay, radians
     */
    public boolean isReachable(LegMount mount, float x, float y, float z, JointAngles scratch, float margin) {
        return inverse(x, y, z, scratch) && withinServoLimits(mount, scratch, margin);
    }
}
