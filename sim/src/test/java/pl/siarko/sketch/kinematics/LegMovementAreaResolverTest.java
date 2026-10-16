package pl.siarko.sketch.kinematics;

import org.junit.jupiter.api.Test;
import processing.core.PVector;

import static org.junit.jupiter.api.Assertions.*;
import static pl.siarko.sketch.Config.*;

class LegMovementAreaResolverTest {

    private static final float EPS = 0.5f;

    private final LegMovementAreaResolver resolver = new LegMovementAreaResolver();

    @Test
    void atLevelHeightMaxReachIsWholeLeg() {
        PVector bounds = resolver.getLengthBounds(0);
        assertEquals(COXA_L + FEMUR_L + TIBIA_L, bounds.y, EPS);
    }

    @Test
    void minNeverExceedsMaxAcrossHeights() {
        // Foot reach in Z is about +-1295 mm (femur at servo limit + tibia)
        for (float z = -1290; z <= 1290; z += 10) {
            PVector bounds = resolver.getLengthBounds(z);
            assertFalse(Float.isNaN(bounds.x), "min is NaN at z=" + z);
            assertFalse(Float.isNaN(bounds.y), "max is NaN at z=" + z);
            assertTrue(bounds.x <= bounds.y, "min > max at z=" + z + ": " + bounds);
        }
    }

    @Test
    void heightOutsideReachGivesNaN() {
        // Documents current behaviour: no validation, callers must stay within reach
        assertTrue(Float.isNaN(resolver.getLengthBounds(-1300).x));
    }

    @Test
    void maxReachShrinksWhenLegGoesDown() {
        assertTrue(resolver.getLengthBounds(-800).y < resolver.getLengthBounds(-200).y);
    }

    @Test
    void maxReachIsPhysicallyReachable() {
        for (float z = -1000; z <= 0; z += 50) {
            float max = resolver.getLengthBounds(z).y;
            float fromFemur = (float) Math.hypot(max - COXA_L, z);
            assertTrue(fromFemur <= FEMUR_L + TIBIA_L + EPS, "z=" + z + " max=" + max);
        }
    }

    @Test
    void borderStraightOutwardIsOuterArc() {
        PVector bounds = resolver.getLengthBounds(-300);
        PVector target = new PVector((bounds.x + bounds.y) / 2, 0);
        PVector border = resolver.getBorderByVector(bounds, new PVector(1, 0), target);
        assertNotNull(border);
        assertEquals(bounds.y, border.x, EPS);
        assertEquals(0, border.y, EPS);
    }

    @Test
    void borderStraightInwardIsInnerArc() {
        PVector bounds = resolver.getLengthBounds(-300);
        PVector target = new PVector((bounds.x + bounds.y) / 2, 0);
        PVector border = resolver.getBorderByVector(bounds, new PVector(-1, 0), target);
        assertNotNull(border);
        assertEquals(bounds.x, border.x, EPS);
        assertEquals(0, border.y, EPS);
    }

    @Test
    void sidewaysBorderHitsOuterArcWithinAngleLimit() {
        PVector bounds = resolver.getLengthBounds(-300);
        PVector target = new PVector((bounds.x + bounds.y) / 2, 0);
        PVector border = resolver.getBorderByVector(bounds, new PVector(0, 1), target);
        assertNotNull(border);
        assertEquals(target.x, border.x, EPS);
        assertTrue(border.y > 0);
        assertEquals(bounds.y, border.mag(), EPS);
        assertTrue(Math.atan2(border.y, border.x) < MAX_SERVO_ANGLE / 2);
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
