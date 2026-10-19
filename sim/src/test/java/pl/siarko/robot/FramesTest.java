package pl.siarko.robot;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

class FramesTest {

    private static final float EPS = 1e-3f;
    private final float[] out = new float[3];

    private void assertPoint(float x, float y, float z) {
        assertEquals(x, out[0], EPS, "x");
        assertEquals(y, out[1], EPS, "y");
        assertEquals(z, out[2], EPS, "z");
    }

    @Test
    void bodyPoseTranslatesAndRotates() {
        BodyPose pose = new BodyPose().set(100, 50, 60, (float) Math.PI / 2);
        // Body +X points along world +Y when yaw is 90 degrees
        Frames.bodyToWorld(pose, 10, 0, 0, out);
        assertPoint(100, 60, 60);
        Frames.worldToBody(pose, 100, 60, 60, out);
        assertPoint(10, 0, 0);
    }

    @Test
    void rollPutsTheRightSideDownAndPitchTheFrontUp() {
        float tilt = (float) Math.toRadians(10);
        BodyPose rolled = new BodyPose().set(0, 0, 60, 0, tilt, 0);
        Frames.bodyToWorld(rolled, 50, 0, 0, out);   // a point on the right
        assertTrue(out[2] < 60, "right side down: " + out[2]);
        assertEquals(60 - 50 * Math.sin(tilt), out[2], EPS);
        BodyPose pitched = new BodyPose().set(0, 0, 60, 0, 0, tilt);
        Frames.bodyToWorld(pitched, 0, 50, 0, out);  // a point in front
        assertEquals(60 + 50 * Math.sin(tilt), out[2], EPS);
    }

    @Test
    void tiltedRoundTrip() {
        BodyPose pose = new BodyPose().set(30, -20, 70, 0.7f, 0.2f, -0.15f);
        Frames.bodyToWorld(pose, 40, -25, -60, out);
        Frames.worldToBody(pose, out[0], out[1], out[2], out);
        assertPoint(40, -25, -60);
        // the body's own z axis tilts but a point keeps its distance from the body centre
        Frames.bodyToWorld(pose, 0, 0, -60, out);
        assertEquals(60, Math.sqrt(Math.pow(out[0] - 30, 2) + Math.pow(out[1] + 20, 2) + Math.pow(out[2] - 70, 2)), EPS);
    }

    @Test
    void floorIsBelowBodyByItsHeight() {
        BodyPose pose = new BodyPose().set(0, 0, 60, 0);
        Frames.worldToBody(pose, 0, 0, 0, out);
        assertPoint(0, 0, -60);
    }

    @Test
    void rotatedLegFrameMirrorsAxes() {
        LegMount mount = new LegMount(-50, 0, 0, (float) Math.PI, 0);
        // A point further out on the -X side is +X in the leg frame
        Frames.bodyToLeg(mount, -150, 10, -40, out);
        assertPoint(100, -10, -40);
    }

    @Test
    void roundTripsThroughAllFrames() {
        BodyPose pose = new BodyPose().set(-30, 70, 55, 0.7f);
        for (LegMount mount : RobotGeometry.LEGS) {
            Frames.worldToLeg(pose, mount, 123, -45, 0, out);
            Frames.legToWorld(pose, mount, out[0], out[1], out[2], out);
            assertPoint(123, -45, 0);
        }
    }
}
