package pl.siarko.robot.gait;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

class SupportPolygonTest {

    private static SupportPolygon square() {
        SupportPolygon p = new SupportPolygon(6);
        p.add(-10, -10);
        p.add(10, 10);
        p.add(10, -10);
        p.add(-10, 10);
        p.build();
        return p;
    }

    @Test
    void marginIsDistanceToNearestEdgeInside() {
        SupportPolygon p = square();
        assertEquals(4, p.getHullSize());
        assertEquals(10, p.margin(0, 0), 1e-4f);
        assertEquals(3, p.margin(7, 0), 1e-4f);
    }

    @Test
    void marginIsNegativeOutside() {
        assertEquals(-5, square().margin(15, 0), 1e-4f);
    }

    @Test
    void interiorPointsAreNotPartOfHull() {
        SupportPolygon p = new SupportPolygon(6);
        p.add(0, 0);
        p.add(20, 0);
        p.add(10, 2);
        p.add(10, 20);
        p.build();
        assertEquals(3, p.getHullSize());
    }

    @Test
    void lessThanThreeFeetIsNeverStable() {
        SupportPolygon p = new SupportPolygon(6);
        p.add(0, 0);
        p.add(10, 0);
        p.build();
        assertEquals(Float.NEGATIVE_INFINITY, p.margin(5, 0));
    }

    @Test
    void triangleMargin() {
        SupportPolygon p = new SupportPolygon(6);
        p.add(0, 0);
        p.add(30, 0);
        p.add(0, 30);
        p.build();
        assertEquals(5, p.margin(5, 10), 1e-4f);
    }
}
