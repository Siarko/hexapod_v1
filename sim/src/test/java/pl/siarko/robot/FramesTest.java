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
