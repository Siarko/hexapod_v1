package pl.siarko.sketch;

import processing.core.PApplet;
import processing.core.PVector;

import java.awt.*;

public class Config {
    public static final String JSON_DATA_PREFIX = "JSON:";
    public static boolean MODEL_DEBUG = false;
    public static float MAX_SERVO_ANGLE = PApplet.radians(145);

    //Length of leg parts in mm
    public static float COXA_L = 270f;
    public static float FEMUR_L = 425f;
    public static float TIBIA_L = 890;

    public static final float MAX_LEG_LEN = COXA_L+FEMUR_L+TIBIA_L;
    public static final float MIN_LEG_LEN = 1200f;

    public static final int LEG_COUNT = 6;

    public static final PVector[] initialLegPosition = new PVector[]{
            new PVector(MIN_LEG_LEN, 0, 0),
            new PVector(MIN_LEG_LEN, 0, 0),
            new PVector(MIN_LEG_LEN, 0, 0),
            new PVector(MIN_LEG_LEN, 0, 0),
            new PVector(MIN_LEG_LEN, 0, 0),
            new PVector(MIN_LEG_LEN, 0, 0),
    };

    /**
     * Rotation on the Z axis -> Origin is not really rotated (too much fuckery with math) but bounding box angles are changed)
     */
    public static final float[] legOriginRotations = new float[]{
            PApplet.radians(45),
            0,
            PApplet.radians(-45),
            PApplet.radians(45),
            0,
            PApplet.radians(-45)

    };


    //DRAWING ONLY CONFIGURATION -> Can't be used for movement logic etc.
    public static final float FLOOR_LEG_Z_POSITION = 0;

    public static final Color COLOR_LIME = new Color(89, 173, 32);

    public static final PVector[] legDrawingTranslations = {
            new PVector(-37,70,0),
            new PVector(-50.5f,0,0),
            new PVector(-37f,-70,0),
            new PVector(37f,-70,0),
            new PVector(50.5f,0,0),
            new PVector(37f,70f,0)
    };

    public static final PVector[] legDrawingRotations = {
            new PVector(0,0,180),
            new PVector(0,0,180),
            new PVector(0,0,180),
            new PVector(0,0,0),
            new PVector(0,0,0),
            new PVector(0,0,0)
    };

    public static final Color[] colors = new Color[]{
            new Color(0xB31717),
            new Color(0xC41EC9),
            new Color(0x2458BF),
            new Color(0x18A9B6),
            new Color(0x2ABA42),
            new Color(0xB6B420),
    };

}
