package pl.siarko.robot;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

class LegKinematicsTest {

    private final LegKinematics kinematics = LegKinematics.DEFAULT;
    private final JointAngles angles = new JointAngles();
    private final float[] out = new float[3];

    @Test
    void inverseThenForwardReturnsPoint() {
        assertTrue(kinematics.inverse(90, 20, -50, angles));
        kinematics.forward(angles, out);
        assertEquals(90, out[0], 0.01f);
        assertEquals(20, out[1], 0.01f);
        assertEquals(-50, out[2], 0.01f);
    }

    @Test
    void outOfReachIsReported() {
        assertFalse(kinematics.inverse(RobotGeometry.MAX_LEG_LENGTH + 5, 0, 0, angles));
    }

    @Test
    void typicalStancePositionIsWithinServoLimits() {
        LegMount middle = RobotGeometry.LEGS[4];
        assertTrue(kinematics.isReachable(JointLimits.simulator(middle), 100, 0, -50, angles, 0));
    }

    @Test
    void coxaLimitDependsOnMount() {
        // Middle leg range is centered on 0, so 80 degrees sideways is outside its +-72.5 degree range
        LegMount middle = RobotGeometry.LEGS[4];
        float a = (float) Math.toRadians(80);
        assertFalse(kinematics.isReachable(JointLimits.simulator(middle), 100 * (float) Math.cos(a), 100 * (float) Math.sin(a), -50, angles, 0));
        // ...but within range of a leg centered on +45 degrees
        LegMount front = RobotGeometry.LEGS[5];
        assertTrue(kinematics.isReachable(JointLimits.simulator(front), 100 * (float) Math.cos(a), 100 * (float) Math.sin(a), -50, angles, 0));
    }

    @Test
    void footTooCloseToBodyIsUnreachable() {
        assertFalse(kinematics.isReachable(JointLimits.simulator(RobotGeometry.LEGS[4]), 5, 0, -50, angles, 0));
    }
}
