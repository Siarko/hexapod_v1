package pl.siarko.sketch.kinematics;

import org.junit.jupiter.api.Test;
import processing.core.PVector;

import static org.junit.jupiter.api.Assertions.*;
import static pl.siarko.robot.RobotGeometry.*;

class LegMovementAreaResolverTest {

    private static final float EPS = 0.05f;

    private final LegMovementAreaResolver resolver = new LegMovementAreaResolver();

    @Test
    void atLevelHeightMaxReachIsWholeLeg() {
        PVector bounds = resolver.getLengthBounds(0);
        assertEquals(COXA_LENGTH + FEMUR_LENGTH + TIBIA_LENGTH, bounds.y, EPS);
    }

    @Test
    void minNeverExceedsMaxAcrossHeights() {
        // Foot reach in Z is about +-129.5 mm (femur at servo limit + tibia)
        for (float z = -129; z <= 129; z += 1) {
            PVector bounds = resolver.getLengthBounds(z);
            assertFalse(Float.isNaN(bounds.x), "min is NaN at z=" + z);
            assertFalse(Float.isNaN(bounds.y), "max is NaN at z=" + z);
            assertTrue(bounds.x <= bounds.y, "min > max at z=" + z + ": " + bounds);
        }
    }

    @Test
    void heightOutsideReachGivesNaN() {
        // Documents current behaviour: no validation, callers must stay within reach
        assertTrue(Float.isNaN(resolver.getLengthBounds(-130).x));
    }

    @Test
    void maxReachShrinksWhenLegGoesDown() {
        assertTrue(resolver.getLengthBounds(-80).y < resolver.getLengthBounds(-20).y);
    }

    @Test
    void maxReachIsPhysicallyReachable() {
        for (float z = -100; z <= 0; z += 5) {
            float max = resolver.getLengthBounds(z).y;
            float fromFemur = (float) Math.hypot(max - COXA_LENGTH, z);
            assertTrue(fromFemur <= FEMUR_LENGTH + TIBIA_LENGTH + EPS, "z=" + z + " max=" + max);
        }
    }

    @Test
    void borderStraightOutwardIsOuterArc() {
        PVector bounds = resolver.getLengthBounds(-30);
        PVector target = new PVector((bounds.x + bounds.y) / 2, 0);
        PVector border = resolver.getBorderByVector(bounds, new PVector(1, 0), target);
        assertNotNull(border);
        assertEquals(bounds.y, border.x, EPS);
        assertEquals(0, border.y, EPS);
    }

    @Test
    void borderStraightInwardIsInnerArc() {
        PVector bounds = resolver.getLengthBounds(-30);
        PVector target = new PVector((bounds.x + bounds.y) / 2, 0);
        PVector border = resolver.getBorderByVector(bounds, new PVector(-1, 0), target);
        assertNotNull(border);
        assertEquals(bounds.x, border.x, EPS);
        assertEquals(0, border.y, EPS);
    }

    @Test
    void sidewaysBorderHitsOuterArcWithinAngleLimit() {
        PVector bounds = resolver.getLengthBounds(-30);
        PVector target = new PVector((bounds.x + bounds.y) / 2, 0);
        PVector border = resolver.getBorderByVector(bounds, new PVector(0, 1), target);
        assertNotNull(border);
        assertEquals(target.x, border.x, EPS);
        assertTrue(border.y > 0);
        assertEquals(bounds.y, border.mag(), EPS);
        assertTrue(Math.atan2(border.y, border.x) < SERVO_RANGE / 2);
    }

    @Test
    void inLineChecksSegmentBounds() {
        PVector a = new PVector(0, 0);
        PVector b = new PVector(10, 0);
        assertTrue(resolver.inLine(a, b, new PVector(5, 0)));
        assertTrue(resolver.inLine(a, b, new PVector(0, 0)));
        assertTrue(resolver.inLine(a, b, new PVector(10, 0)));
        assertFalse(resolver.inLine(a, b, new PVector(11, 0)));
        assertFalse(resolver.inLine(a, b, new PVector(-1, 0)));
    }
}
