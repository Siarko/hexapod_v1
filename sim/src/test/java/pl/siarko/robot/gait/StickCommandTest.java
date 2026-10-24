package pl.siarko.robot.gait;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;

/** The sticks -> planner mapping; firmware test_gait_driver test_stick_command_cases pins the same cases */
class StickCommandTest {

    private static final float T = StickCommand.MAX_TILT;

    /** leftX, leftY, rightX, rightY, maxSpeed, tilt, dance -> vx, vy, vz, yawRate, roll, pitch */
    private static final Object[][] CASES = {
            // forward at full stick, no limit set: MAX_SPEED
            {0, 100, 0, 0, 0, false, false, 0f, 160f, 0f, 0f, 0f, 0f},
            // forward and sideways at the 80 mm/s limit: the speed is limited as a whole
            {0, 100, 100, 0, 80, false, false, 56.568542f, 56.568542f, 0f, 0f, 0f, 0f},
            // inside the dead zone: nothing
            {4, -4, 3, -3, 0, false, false, 0f, 0f, 0f, 0f, 0f, 0f},
            // a limit below MIN_SPEED_LIMIT; turning right (clockwise), lowering the body
            {50, 0, 0, -50, 10, false, false, 0f, 0f, -10f, -0.3f, 0f, 0f},
            // B10: walking at full speed while raising the body - the height rate does not take speed away
            {0, 100, 0, 100, 0, false, false, 0f, 160f, 20f, 0f, 0f, 0f},
            // stick mode TILT: the right stick tilts, the left walks and turns; no crab, no height
            {-50, 60, 40, -100, 200, true, false, 0f, 96f, 0f, 0.3f, 0.4f * T, T},
            // dancing: on the spot, the right stick tilts
            {30, 60, 0, 50, 0, false, true, 0f, 0f, 0f, 0f, 0f, -0.5f * T},
    };

    @Test
    void mapsTheSticksLikeTheRobot() {
        StickCommand c = new StickCommand();
        for (Object[] k : CASES) {
            c.set((int) k[0], (int) k[1], (int) k[2], (int) k[3], (int) k[4], (boolean) k[5], (boolean) k[6]);
            String what = java.util.Arrays.toString(k);
            assertEquals((float) k[7], c.vx, 1e-4f, what + " vx");
            assertEquals((float) k[8], c.vy, 1e-4f, what + " vy");
            assertEquals((float) k[9], c.vz, 1e-4f, what + " vz");
            assertEquals((float) k[10], c.yawRate, 1e-6f, what + " yawRate");
            assertEquals((float) k[11], c.roll, 1e-6f, what + " roll");
            assertEquals((float) k[12], c.pitch, 1e-6f, what + " pitch");
        }
    }
}
