package pl.siarko.sketch.kinematics.gait;

import org.junit.jupiter.api.Test;
import pl.siarko.robot.BodyPose;
import pl.siarko.robot.Frames;
import pl.siarko.robot.JointAngles;
import pl.siarko.robot.LegKinematics;
import pl.siarko.robot.RobotGeometry;

import static org.junit.jupiter.api.Assertions.*;

/** The puppet: the sticks move the selected leg's foot in the body frame (through the IK), within the servo travel */
class ManualControlGaitTest {

    private final ManualControlGait manual = new ManualControlGait();
    private final JointAngles angles = new JointAngles();

    /** Every leg's foot at (x, 0, z) in its own frame */
    private void startWithFeetAt(float x, float z) {
        assertTrue(LegKinematics.DEFAULT.inverse(x, 0, z, angles));
        float[] joints = new float[RobotGeometry.LEG_COUNT * 3];
        for (int i = 0; i < RobotGeometry.LEG_COUNT; i++) {
            joints[i * 3] = angles.coxa;
            joints[i * 3 + 1] = angles.femur;
            joints[i * 3 + 2] = angles.tibia;
        }
        manual.startFrom(joints, new BodyPose());
    }

    /** Leg 0's foot in the body frame */
    private float[] foot0() {
        float[] leg = new float[3], body = new float[3];
        LegKinematics.DEFAULT.forward(manual.getLeg(0, angles), leg);
        Frames.legToBody(RobotGeometry.LEGS[0], leg[0], leg[1], leg[2], body);
        return body;
    }

    @Test
    void theSticksMoveTheFootInTheBodyFrame() {
        startWithFeetAt(110, -60);
        float[] before = foot0();
        int[] changes = {0};
        manual.onJointsChanged(() -> changes[0]++);
        manual.setSticks(0, 100, 0);   // forward, full stick
        manual.moveFoot(0.1f);
        float[] after = foot0();
        assertEquals(before[0], after[0], 1e-2);
        assertEquals(before[1] + ManualControlGait.FOOT_SPEED * 0.1f, after[1], 1e-2);
        assertEquals(before[2], after[2], 1e-2);
        assertEquals(1, changes[0]);
        manual.setSticks(-100, 0, 100);   // left and up
        manual.moveFoot(0.1f);
        float[] then = foot0();
        assertEquals(after[0] - 5, then[0], 1e-2);
        assertEquals(after[2] + 5, then[2], 1e-2);
    }

    @Test
    void theDeadZoneAndUnreachableFeetChangeNothing() {
        startWithFeetAt(110, -60);
        float[] joints = manual.getJoints().clone();
        manual.setSticks(4, -4, 4);   // within the dead zone (StickCommand.DEADZONE 5)
        manual.moveFoot(0.1f);
        assertArrayEquals(joints, manual.getJoints());
        // a foot near the end of the reach: further out is refused, the leg stays
        startWithFeetAt(RobotGeometry.MAX_LEG_LENGTH - 2, 0);
        joints = manual.getJoints().clone();
        manual.setSticks(-100, 0, 0);   // leg 0 points left (-X): left = further out
        for (int k = 0; k < 5; k++) {
            manual.moveFoot(0.1f);
        }
        assertArrayEquals(joints, manual.getJoints());
    }

    @Test
    void aJointStaysWithinItsTravel() {
        startWithFeetAt(110, -60);
        manual.setJoint(0, 10);   // far beyond any servo
        assertTrue(manual.getJoint(0) < Math.toRadians(90));
        manual.setJoint(0, 0.1f);
        assertEquals(0.1f, manual.getJoint(0), 1e-6);
    }
}
