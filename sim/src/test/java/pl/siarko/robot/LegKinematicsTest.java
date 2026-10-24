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

    // --- from the old sketch.kinematics IK / FK tests (S-IK: the wrappers are gone) ---

    @Test
    void fullyStretchedLegHasZeroAngles() {
        // slightly inside the reach - acos of exactly 1 is numerically fragile
        assertTrue(kinematics.inverse(RobotGeometry.COXA_LENGTH + RobotGeometry.FEMUR_LENGTH + RobotGeometry.TIBIA_LENGTH - 0.001f, 0, 0, angles));
        assertEquals(0, angles.coxa, 1e-3f);
        assertEquals(0, angles.femur, 0.01f);
        assertEquals(0, angles.tibia, 0.02f);
    }

    @Test
    void coxaAngleFollowsTheTargetHeading() {
        kinematics.inverse(80, 80, -30, angles);
        assertEquals(Math.PI / 4, angles.coxa, 1e-3f);
        kinematics.inverse(80, -80, -30, angles);
        assertEquals(-Math.PI / 4, angles.coxa, 1e-3f);
        kinematics.inverse(0, 110, -30, angles);
        assertEquals(Math.PI / 2, angles.coxa, 1e-3f);
    }

    @Test
    void aTargetBelowTheLegBendsTheKneeDown() {
        assertTrue(kinematics.inverse(100, 0, -50, angles));
        assertTrue(angles.tibia > 0, "tibia " + angles.tibia);
    }

    @Test
    void anUnreachableTargetIsReported() {
        assertFalse(kinematics.inverse(RobotGeometry.COXA_LENGTH + RobotGeometry.FEMUR_LENGTH + RobotGeometry.TIBIA_LENGTH + 10, 0, 0, angles));
        assertTrue(Float.isNaN(angles.tibia));
    }

    @Test
    void forwardKinematicsOfAStraightLegAndARightAngleKnee() {
        kinematics.forward(angles.set(0, 0, 0), out);
        assertEquals(RobotGeometry.COXA_LENGTH + RobotGeometry.FEMUR_LENGTH + RobotGeometry.TIBIA_LENGTH, out[0], 0.05f);
        assertEquals(0, out[2], 0.05f);
        // femur level, tibia straight down
        kinematics.forward(angles.set(0, 0, (float) (Math.PI / 2)), out);
        assertEquals(RobotGeometry.COXA_LENGTH + RobotGeometry.FEMUR_LENGTH, out[0], 0.05f);
        assertEquals(-RobotGeometry.TIBIA_LENGTH, out[2], 0.05f);
    }

    @Test
    void inverseThenForwardOverTheWholeReach() {
        float minReach = Math.abs(RobotGeometry.FEMUR_LENGTH - RobotGeometry.TIBIA_LENGTH) + 2;
        float maxReach = RobotGeometry.FEMUR_LENGTH + RobotGeometry.TIBIA_LENGTH - 2;
        int checked = 0;
        for (float heading = -1.2f; heading <= 1.2f; heading += 0.4f) {
            for (float radial = RobotGeometry.COXA_LENGTH - 60; radial <= RobotGeometry.COXA_LENGTH + 130; radial += 10) {
                for (float z = -120; z <= 120; z += 10) {
                    float fromFemur = (float) Math.hypot(radial - RobotGeometry.COXA_LENGTH, z);
                    if (radial <= 0 || fromFemur < minReach || fromFemur > maxReach) {
                        continue;
                    }
                    float x = (float) (radial * Math.cos(heading)), y = (float) (radial * Math.sin(heading));
                    assertTrue(kinematics.inverse(x, y, z, angles));
                    kinematics.forward(angles, out);
                    assertEquals(x, out[0], 0.05f);
                    assertEquals(y, out[1], 0.05f);
                    assertEquals(z, out[2], 0.05f);
                    checked++;
                }
            }
        }
        assertTrue(checked > 100);
    }
}
