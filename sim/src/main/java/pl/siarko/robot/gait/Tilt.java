package pl.siarko.robot.gait;

/**
 * A body tilt for the level frame <-> body frame step: cosines and sines of roll and pitch, found again only
 * when the angles change (the reach checks use them hundreds of times per tick). C++: gait/tilt.h.
 */
final class Tilt {
    /** No tilt */
    static final Tilt LEVEL = new Tilt();

    float roll = 0, pitch = 0;
    boolean level = true;
    float cr = 1, sr = 0, cp = 1, sp = 0;

    void set(float roll, float pitch) {
        if (roll == this.roll && pitch == this.pitch) {
            return;
        }
        this.roll = roll;
        this.pitch = pitch;
        level = roll == 0 && pitch == 0;
        cr = (float) Math.cos(roll);
        sr = (float) Math.sin(roll);
        cp = (float) Math.cos(pitch);
        sp = (float) Math.sin(pitch);
    }
}
