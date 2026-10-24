package pl.siarko.sketch;

import java.awt.*;

/**
 * Application settings. Robot dimensions live in {@link pl.siarko.robot.RobotGeometry}.
 */
public class Config {
    public static final String JSON_DATA_PREFIX = "JSON:";
    public static final boolean MODEL_DEBUG = false;
    /** The speed governor's share is shown (status lines) below this - 1 = not limiting */
    public static final float GOVERNOR_SHOWN_BELOW = 0.97f;

    //DRAWING ONLY CONFIGURATION -> Can't be used for movement logic etc.
    public static final float FLOOR_LEG_Z_POSITION = 0;

    /** Per-leg colors, indexed like RobotGeometry.LEGS */
    public static final Color[] colors = new Color[]{
            new Color(0xB31717),
            new Color(0xC41EC9),
            new Color(0x2458BF),
            new Color(0x18A9B6),
            new Color(0x2ABA42),
            new Color(0xB6B420),
    };

}
