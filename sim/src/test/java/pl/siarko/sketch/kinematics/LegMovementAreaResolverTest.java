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
}
