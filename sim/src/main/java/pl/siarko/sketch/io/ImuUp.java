package pl.siarko.sketch.io;

/**
 * The robot's IMU reading as an up vector in the body frame (firmware hardware/imu/imuFrame.h): where up is, seen from
 * the body - defined in every orientation (picked up, fallen over, upside down). Roll / pitch (as BodyPose) only while
 * the body is upright enough: Euler angles flip past 90 deg of pitch (the user saw the view turn about the vertical).
 */
public final class ImuUp {

    /** Roll / pitch are given up to this tilt, rad (firmware ImuFrame::USABLE_TILT) */
    public static final float USABLE_TILT = (float) Math.toRadians(60);

    private ImuUp() {
    }

    /** From vertical, 0..pi rad */
    public static float tilt(float[] up) {
        return (float) Math.acos(Math.max(-1, Math.min(1, up[2])));
    }

    public static boolean usable(float[] up) {
        return tilt(up) <= USABLE_TILT;
    }

    /** > 0 = the right side down (BodyPose.roll) - meaningful while usable */
    public static float roll(float[] up) {
        return (float) Math.atan2(-up[0], up[2]);
    }

    /** > 0 = the front up (BodyPose.pitch) - meaningful while usable */
    public static float pitch(float[] up) {
        return (float) Math.atan2(up[1], Math.hypot(up[0], up[2]));
    }

    /** The up vector of a body tilted by roll, then pitch (the firmware of 2026-10-25 morning sent those) */
    public static void fromRollPitch(float roll, float pitch, float[] up) {
        up[0] = (float) (-Math.sin(roll) * Math.cos(pitch));
        up[1] = (float) Math.sin(pitch);
        up[2] = (float) (Math.cos(roll) * Math.cos(pitch));
    }

    /** "tilt 12.3 (r -5.0 p 11.1)" / "tilt 110.0 upside down" - degrees */
    public static String describe(float[] up) {
        float tilt = tilt(up);
        String state = tilt > Math.PI / 2 ? " upside down" : tilt > Math.PI / 4 ? " tipped" : "";
        if (usable(up)) {
            return String.format(java.util.Locale.ROOT, "tilt %.1f (r %.1f p %.1f)%s", Math.toDegrees(tilt),
                    Math.toDegrees(roll(up)), Math.toDegrees(pitch(up)), state);
        }
        return String.format(java.util.Locale.ROOT, "tilt %.1f%s", Math.toDegrees(tilt), state);
    }
}
