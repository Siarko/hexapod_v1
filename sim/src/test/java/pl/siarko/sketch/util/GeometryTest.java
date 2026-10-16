package pl.siarko.sketch.util;

import org.junit.jupiter.api.Test;
import processing.core.PVector;

import java.util.Arrays;
import java.util.Comparator;

import static org.junit.jupiter.api.Assertions.*;

class GeometryTest {

    private static final float EPS = 1e-4f;

    private static void assertPoint(float x, float y, PVector actual) {
        assertEquals(x, actual.x, EPS, "x");
        assertEquals(y, actual.y, EPS, "y");
    }

    @Test
    void lineLineIntersectionOfAxes() {
        PVector p = Geometry.lineLineIntersection(
                new PVector(-1, 0), new PVector(1, 0),
                new PVector(0, -1), new PVector(0, 1));
        assertPoint(0, 0, p);
    }

    @Test
    void lineLineIntersectionOfDiagonals() {
        PVector p = Geometry.lineLineIntersection(
                new PVector(0, 0), new PVector(4, 4),
                new PVector(0, 4), new PVector(4, 0));
        assertPoint(2, 2, p);
    }

    @Test
    void lineLineIntersectionOutsideSegments() {
        // Lines are infinite - intersection may lie beyond the given points
        PVector p = Geometry.lineLineIntersection(
                new PVector(0, 1), new PVector(1, 1),
                new PVector(5, 0), new PVector(5, 0.5f));
        assertPoint(5, 1, p);
    }

    @Test
    void lineThroughCircleCenterHitsBothSides() {
        PVector[] points = Geometry.lineCircleIntersection(
                new PVector(-10, 0), new PVector(10, 0), new PVector(), 5);
        assertNotNull(points);
        assertEquals(2, points.length);
        Arrays.sort(points, Comparator.comparingDouble(p -> p.x));
        assertPoint(-5, 0, points[0]);
        assertPoint(5, 0, points[1]);
    }

    @Test
    void lineCircleIntersectionWithOffsetCenter() {
        PVector[] points = Geometry.lineCircleIntersection(
                new PVector(3, -10), new PVector(3, 10), new PVector(3, 2), 4);
        assertNotNull(points);
        assertEquals(2, points.length);
        Arrays.sort(points, Comparator.comparingDouble(p -> p.y));
        assertPoint(3, -2, points[0]);
        assertPoint(3, 6, points[1]);
    }

    @Test
    void tangentLineHasSingleIntersection() {
        PVector[] points = Geometry.lineCircleIntersection(
                new PVector(-10, 5), new PVector(10, 5), new PVector(), 5);
        assertNotNull(points);
        assertEquals(1, points.length);
        assertPoint(0, 5, points[0]);
    }

    @Test
    void lineMissingCircleReturnsNull() {
        assertNull(Geometry.lineCircleIntersection(
                new PVector(-10, 6), new PVector(10, 6), new PVector(), 5));
    }

    @Test
    void nonPositiveRadiusReturnsNull() {
        assertNull(Geometry.lineCircleIntersection(
                new PVector(-10, 0), new PVector(10, 0), new PVector(), 0));
    }

    @Test
    void parabolaVertexCoefficients() {
        // y = 2x^2 - 3x + 1
        PVector abc = Geometry.getParabolaVertex(
                new PVector(0, 1), new PVector(1, 0), new PVector(2, 3));
        assertEquals(2, abc.x, EPS);
        assertEquals(-3, abc.y, EPS);
        assertEquals(1, abc.z, EPS);
    }

    @Test
    void parabolaYPointForStepArc() {
        // Same shape MovementService uses: starts and ends at 0, peaks in the middle
        PVector start = new PVector(0, 0);
        PVector peak = new PVector(50, 30);
        PVector end = new PVector(100, 0);
        assertEquals(0, Geometry.getParabolaYPoint(start, peak, end, 0), EPS);
        assertEquals(30, Geometry.getParabolaYPoint(start, peak, end, 50), EPS);
        assertEquals(0, Geometry.getParabolaYPoint(start, peak, end, 100), EPS);
        assertEquals(22.5f, Geometry.getParabolaYPoint(start, peak, end, 25), EPS);
    }
}
