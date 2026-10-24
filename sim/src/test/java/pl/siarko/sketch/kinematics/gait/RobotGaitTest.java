package pl.siarko.sketch.kinematics.gait;

import org.junit.jupiter.api.Test;
import pl.siarko.sketch.io.ConnectionManager;
import pl.siarko.sketch.io.RobotLink;
import processing.data.JSONObject;

import static org.junit.jupiter.api.Assertions.*;

/** The robot's telemetry played back in the robot's time, late by PLAYBACK_DELAY_MS (150 ms), resynchronised when needed */
class RobotGaitTest {

    private final RobotLink link = new RobotLink(new ConnectionManager());
    private final RobotGait gait = new RobotGait(link);

    /** One telemetry sample: robot ms, legs driven (bit mask), body x (mm), every joint of the driven legs at joint (rad) */
    private void sample(long ms, int driven, float x, float joint) {
        StringBuilder text = new StringBuilder("{\"type\":\"telemetry\",\"data\":{\"dropped\":0,\"samples\":[[")
                .append(ms).append(",0,").append(driven).append(',').append(Math.round(x * 10)).append(",0,800,0");
        for (int j = 0; j < 18; j++) {
            text.append(',').append(Math.round(Math.toDegrees(joint) * 10));
        }
        link.handle(JSONObject.parse(text.append(",0,0]]}}").toString()));
    }

    @Test
    void playedLateByTheDelay() {
        assertFalse(gait.update(10_000));   // nothing yet
        sample(1000, 63, 5, 0.1f);
        // the first sample sets the clock: robot 1000 ms = local 10 000 + 150 ms
        assertFalse(gait.update(10_000));
        assertFalse(gait.update(10_149));
        assertTrue(gait.update(10_150));
        assertEquals(5, gait.getBodyPose().x, 1e-4);
        sample(1020, 63, 6, 0.1f);
        gait.update(10_169);
        assertEquals(5, gait.getBodyPose().x, 1e-4);   // due at 10 170
        gait.update(10_170);
        assertEquals(6, gait.getBodyPose().x, 1e-4);
    }

    @Test
    void aStalledStreamOrARestartedRobotStartsAgain() {
        sample(1000, 63, 1, 0);
        gait.update(10_000);
        gait.update(10_150);
        // the next sample 2 s late (more than RESYNC_MS behind its time): played from now + the delay again
        sample(1020, 63, 2, 0);
        gait.update(12_000);
        assertEquals(1, gait.getBodyPose().x, 1e-4);
        gait.update(12_150);
        assertEquals(2, gait.getBodyPose().x, 1e-4);
        // the robot restarted (its clock went back): the same
        sample(50, 63, 3, 0);
        gait.update(12_200);
        assertEquals(2, gait.getBodyPose().x, 1e-4);
        gait.update(12_350);
        assertEquals(3, gait.getBodyPose().x, 1e-4);
    }

    @Test
    void undrivenLegsKeepTheirLastCommand() {
        sample(1000, 63, 0, 0.2f);
        gait.update(0);
        gait.update(150);
        sample(1020, 0b000011, 0, -0.3f);   // only legs 0 and 1 commanded
        gait.update(170);
        float[] commanded = gait.getCommanded();
        assertEquals(-0.3f, commanded[0], 1e-3);
        assertEquals(-0.3f, commanded[5], 1e-3);
        assertEquals(0.2f, commanded[6], 1e-3);   // leg 2: the last command
        assertEquals(0b000011, gait.getLastDriven());
    }

    @Test
    void resyncForgetsUntilTheNextSample() {
        sample(1000, 63, 0, 0);
        gait.update(0);
        gait.update(150);
        assertEquals(63, gait.getLastDriven());
        gait.resync();
        assertEquals(0, gait.getLastDriven());   // Manual must not start from old angles
        assertFalse(gait.update(200));
        sample(1020, 63, 0, 0);
        assertFalse(gait.update(300));   // the next sample is played from now + the delay
        assertTrue(gait.update(450));
        assertEquals(63, gait.getLastDriven());
    }
}
