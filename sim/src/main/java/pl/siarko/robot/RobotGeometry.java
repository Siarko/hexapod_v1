package pl.siarko.robot;

/**
 * Physical description of the robot - the single source of truth for kinematics and rendering.
 * Lengths in mm (same units as the STL models), angles in radians.
 */
public final class RobotGeometry {

    private RobotGeometry() {
    }

    public static final float COXA_LENGTH = 27f;
    public static final float FEMUR_LENGTH = 42.5f;
    public static final float TIBIA_LENGTH = 89f;

    /** Full range of motion of every servo, centered around its neutral position */
    public static final float SERVO_RANGE = (float) Math.toRadians(145);

    /** Tibia servo neutral position relative to a straight femur-tibia line */
    public static final float TIBIA_ANGLE_OFFSET = 1.26536371f;

    public static final float MAX_LEG_LENGTH = COXA_LENGTH + FEMUR_LENGTH + TIBIA_LENGTH;

    private static final float PI = (float) Math.PI;
    private static final float DEG_45 = PI / 4;

    /**
     * Legs on the -X side have their local frame rotated by 180 degrees.
     * Front and back legs point 45 degrees away from the middle ones.
     */
    public static final LegMount[] LEGS = {
            new LegMount(-37f, 70f, 0, PI, -DEG_45),
            new LegMount(-50.5f, 0, 0, PI, 0),
            new LegMount(-37f, -70f, 0, PI, DEG_45),
            new LegMount(37f, -70f, 0, 0, -DEG_45),
            new LegMount(50.5f, 0, 0, 0, 0),
            new LegMount(37f, 70f, 0, 0, DEG_45),
    };

    public static final int LEG_COUNT = LEGS.length;

    /** The whole robot with its battery, kg (weighed by the user 2026-10-20) */
    public static final float MASS_KG = 0.715f;

    /** HD-1810MG stall torque at 6 V: 3.9 kg cm, N m */
    public static final float SERVO_STALL_TORQUE = 3.9f * 9.81f / 100;

    /** Body height lying on the floor (the planner's default rest height): below it the legs carry nothing, mm */
    public static final float BODY_REST_HEIGHT = 20f;

    /** Initial foot position in each leg's frame */
    public static final float INITIAL_FOOT_DISTANCE = 120f;
}
