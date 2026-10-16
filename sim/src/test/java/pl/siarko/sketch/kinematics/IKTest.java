package pl.siarko.sketch.kinematics;

import org.junit.jupiter.api.Test;
import processing.core.PVector;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;
import static pl.siarko.sketch.Config.*;

class IKTest {

    /** Lengths are in mm and ~1000, so float math is good to a fraction of a mm */
    private static final float POSITION_EPS = 0.5f;
    private static final float ANGLE_EPS = 1e-3f;

    private static IK ik() {
        IK ik = new IK();
        ik.setCoxaLength(COXA_L);
        ik.setFemurLength(FEMUR_L);
        ik.setTibiaLength(TIBIA_L);
        return ik;
    }

    private static FK fk() {
        FK fk = new FK();
        fk.setCoxaLength(COXA_L);
        fk.setFemurLength(FEMUR_L);
        fk.setTibiaLength(TIBIA_L);
        return fk;
    }

    private static void assertPosition(PVector expected, PVector actual) {
        assertEquals(expected.x, actual.x, POSITION_EPS, "x of " + expected);
        assertEquals(expected.y, actual.y, POSITION_EPS, "y of " + expected);
        assertEquals(expected.z, actual.z, POSITION_EPS, "z of " + expected);
    }

    @Test
    void fullyStretchedLegHasZeroAngles() {
        // Slightly inside max reach - acos of exactly 1 is numerically fragile
        IK.IKResult r = ik().calculate(new PVector(COXA_L + FEMUR_L + TIBIA_L - 0.01f, 0, 0));
        assertEquals(0, r.getAngleCoxa(), ANGLE_EPS);
        assertEquals(0, r.getAngleFemur(), 0.01f);
        assertEquals(0, r.getAngleTibia(), 0.02f);
    }

    @Test
    void coxaAngleFollowsTargetHeading() {
        assertEquals(Math.PI / 4, ik().calculate(new PVector(800, 800, -300)).getAngleCoxa(), ANGLE_EPS);
        assertEquals(-Math.PI / 4, ik().calculate(new PVector(800, -800, -300)).getAngleCoxa(), ANGLE_EPS);
        assertEquals(Math.PI / 2, ik().calculate(new PVector(0, 1100, -300)).getAngleCoxa(), ANGLE_EPS);
    }

    @Test
    void targetBelowLegBendsKneeDown() {
        IK.IKResult r = ik().calculate(new PVector(1000, 0, -500));
        assertTrue(r.getAngleTibia() > 0, "tibia angle should be positive, was " + r.getAngleTibia());
        assertFalse(Float.isNaN(r.getAngleFemur()));
    }

    @Test
    void unreachableTargetGivesNaN() {
        // Documents current behaviour: IK does not validate reach, callers must
        IK.IKResult r = ik().calculate(new PVector(COXA_L + FEMUR_L + TIBIA_L + 100, 0, 0));
        assertTrue(Float.isNaN(r.getAngleTibia()));
    }

    @Test
    void offsetsAreAddedToAngles() {
        PVector target = new PVector(900, 300, -400);
        IK.IKResult plain = ik().calculate(target);
        IK.IKResult offset = ik().setOffsets(0.1f, -0.2f, 0.3f).calculate(target);
        assertEquals(plain.getAngleCoxa() + 0.1f, offset.getAngleCoxa(), ANGLE_EPS);
        assertEquals(plain.getAngleFemur() - 0.2f, offset.getAngleFemur(), ANGLE_EPS);
        assertEquals(plain.getAngleTibia() + 0.3f, offset.getAngleTibia(), ANGLE_EPS);
    }

    @Test
    void forwardKinematicsOfStraightLeg() {
        assertPosition(new PVector(COXA_L + FEMUR_L + TIBIA_L, 0, 0), fk().calculate(new PVector()));
    }

    @Test
    void forwardKinematicsOfRightAngleKnee() {
        // Femur horizontal, tibia pointing straight down
        PVector p = fk().calculate(new PVector(0, 0, (float) (Math.PI / 2)));
        assertPosition(new PVector(COXA_L + FEMUR_L, 0, -TIBIA_L), p);
    }

    @Test
    void inverseThenForwardReturnsTarget() {
        IK ik = ik();
        FK fk = fk();
        List<PVector> targets = reachableTargets();
        assertFalse(targets.isEmpty());
        for (PVector target : targets) {
            PVector angles = ik.calculate(target).asVector();
            assertPosition(target, fk.calculate(angles));
        }
    }

    /** Grid of targets strictly inside the femur+tibia annulus, in several headings */
    private static List<PVector> reachableTargets() {
        float minReach = Math.abs(FEMUR_L - TIBIA_L) + 20;
        float maxReach = FEMUR_L + TIBIA_L - 20;
        List<PVector> result = new ArrayList<>();
        for (float heading = -1.2f; heading <= 1.2f; heading += 0.4f) {
            for (float radial = COXA_L - 600; radial <= COXA_L + 1300; radial += 100) {
                for (float z = -1200; z <= 1200; z += 100) {
                    float fromFemur = (float) Math.hypot(radial - COXA_L, z);
                    if (radial <= 0 || fromFemur < minReach || fromFemur > maxReach) {
                        continue;
                    }
                    result.add(new PVector(
                            (float) (radial * Math.cos(heading)),
                            (float) (radial * Math.sin(heading)),
                            z));
                }
            }
        }
        return result;
    }
}
