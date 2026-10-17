package pl.siarko.robot;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

class RobotGeometryTest {

    private static final float EPS = 1e-4f;

    @Test
    void frontAndBackCoxaAxesAre74mmApart() {
        // Measured on the real robot
        LegMount[] legs = RobotGeometry.LEGS;
        assertEquals(74f, Math.abs(legs[0].x - legs[5].x), EPS);
        assertEquals(74f, Math.abs(legs[2].x - legs[3].x), EPS);
    }

    @Test
    void everyLegPointsAwayFromBodyCenter() {
        for (LegMount leg : RobotGeometry.LEGS) {
            double hx = Math.cos(leg.neutralHeading());
            double hy = Math.sin(leg.neutralHeading());
            assertTrue(hx * leg.x + hy * leg.y > 0, "leg at " + leg.x + "," + leg.y + " points inwards");
        }
    }

    @Test
    void legsAreMirroredAcrossBothAxes() {
        LegMount[] legs = RobotGeometry.LEGS;
        for (LegMount a : legs) {
            boolean mirrorX = false, mirrorY = false;
            for (LegMount b : legs) {
                mirrorX |= Math.abs(a.x + b.x) < EPS && Math.abs(a.y - b.y) < EPS;
                mirrorY |= Math.abs(a.x - b.x) < EPS && Math.abs(a.y + b.y) < EPS;
            }
            assertTrue(mirrorX && mirrorY, "no mirror for leg at " + a.x + "," + a.y);
        }
    }

    @Test
    void neutralHeadingsAreSymmetric() {
        // Opposite legs (mirrored through the body center) point in opposite directions
        LegMount[] legs = RobotGeometry.LEGS;
        for (int i = 0; i < 3; i++) {
            LegMount a = legs[i], b = legs[i + 3];
            assertEquals(-a.x, b.x, EPS);
            assertEquals(-a.y, b.y, EPS);
            assertEquals(Math.cos(a.neutralHeading()), -Math.cos(b.neutralHeading()), EPS);
            assertEquals(Math.sin(a.neutralHeading()), -Math.sin(b.neutralHeading()), EPS);
        }
    }
}
