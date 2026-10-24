package pl.siarko.robot.gait;

/**
 * Remote sticks -> what the planner gets: the body velocity and, in stick mode TILT, the body tilt. The robot's
 * mapping (user, 2026-10-19): left y = forward / back, left x = turn (right = clockwise); right x = sideways (crab,
 * right = +X), right y = body height; the walking speed (left y, right x) is limited as a whole, the height rate on
 * its own. Stick mode TILT: the right stick's deflection is the body's roll (right = the right side down) and pitch
 * (forward = the front down) - no crab, no height. Dancing: no walking, no turning, the right stick tilts.
 *
 * Shared by the firmware (GaitDriver) and the simulator (FreeGait) so both drive the planner alike. Allocation free.
 * C++: gait/stickCommand.h (keep both in sync - StickCommandTest / test_gait_driver pin the same cases).
 */
public final class StickCommand {

    /** A stick axis goes -AXIS_MAX..AXIS_MAX */
    public static final int AXIS_MAX = 100;
    /** Stick values within +-DEADZONE count as 0 - a released web joystick may not return exactly 0 */
    public static final int DEADZONE = 5;
    /** Walking speed with the stick fully out (any direction) when the remote sets no limit, mm/s */
    public static final float MAX_SPEED = 160;
    /** Lowest speed limit the remote can set, mm/s */
    public static final float MIN_SPEED_LIMIT = 20;
    /** rad/s at full left x */
    public static final float MAX_YAW_RATE = 0.6f;
    /** Body height rate at full right y, mm/s */
    public static final float MAX_HEIGHT_RATE = 20;
    /** Body tilt at full stick in stick mode TILT, rad (the planner's maxTilt) */
    public static final float MAX_TILT = (float) Math.toRadians(20);

    /** Body velocity: mm/s along body X (right) / Y (forward), height mm/s, rad/s (counter-clockwise) */
    public float vx, vy, vz, yawRate;
    /** Stick mode TILT (or dancing): the body tilt wanted, rad; 0 otherwise */
    public float roll, pitch;

    /** One axis -AXIS_MAX..AXIS_MAX -> -1..1, the dead zone 0 */
    public static float axis(int value) {
        if (value > -DEADZONE && value < DEADZONE) {
            return 0;
        }
        return (float) value / AXIS_MAX;
    }

    /** Walking speed at full stick: the remote's limit within MIN_SPEED_LIMIT..MAX_SPEED, MAX_SPEED if not set (<= 0) */
    public static float speedLimit(int maxSpeed) {
        if (maxSpeed <= 0) {
            return MAX_SPEED;
        }
        float limit = maxSpeed;
        return limit < MIN_SPEED_LIMIT ? MIN_SPEED_LIMIT : limit > MAX_SPEED ? MAX_SPEED : limit;
    }

    /**
     * @param maxSpeed the remote's speed limit, mm/s (<= 0: not set)
     * @param tilt     stick mode TILT
     * @param dance    dancing (on four legs, the planner can dance): on the spot, the right stick tilts
     * @return this
     */
    public StickCommand set(int leftX, int leftY, int rightX, int rightY, int maxSpeed, boolean tilt, boolean dance) {
        float limit = speedLimit(maxSpeed);
        if (tilt || dance) {
            roll = axis(rightX) * MAX_TILT;
            pitch = -axis(rightY) * MAX_TILT;
            vx = 0;
            vz = 0;
            vy = dance ? 0 : axis(leftY) * limit;
            yawRate = dance ? 0 : -axis(leftX) * MAX_YAW_RATE;
            return this;
        }
        roll = pitch = 0;
        vx = axis(rightX) * limit;   // crab
        vy = axis(leftY) * limit;
        // forward and sideways together (two sticks, or a square web joystick): limit the speed, not each axis
        float speed = (float) Math.sqrt(vx * vx + vy * vy);
        if (speed > limit) {
            vx *= limit / speed;
            vy *= limit / speed;
        }
        vz = axis(rightY) * MAX_HEIGHT_RATE;
        yawRate = -axis(leftX) * MAX_YAW_RATE;
        return this;
    }
}
