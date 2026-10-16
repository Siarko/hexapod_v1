package pl.siarko.sketch.util;

import processing.core.PVector;

public class Geometry {

    /**
     * @param pointA One point on line
     * @param pointB Second point on line
     * @param center Center of a circle
     * @param radius Radius of a circle
     * @return Point/s of intersection
     */
    public static PVector[] lineCircleIntersection(PVector pointA, PVector pointB, PVector center, double radius) {
        if(radius <= 0){
            return null;
        }
        double baX = pointB.x - pointA.x;
        double baY = pointB.y - pointA.y;
        double caX = center.x - pointA.x;
        double caY = center.y - pointA.y;

        double a = baX * baX + baY * baY;
        double bBy2 = baX * caX + baY * caY;
        double c = caX * caX + caY * caY - radius * radius;

        double pBy2 = bBy2 / a;
        double q = c / a;

        double disc = pBy2 * pBy2 - q;
        if (disc < 0) {
            return null;
        }
        // if disc == 0 ... dealt with later
        double tmpSqrt = Math.sqrt(disc);
        double abScalingFactor1 = -pBy2 + tmpSqrt;
        double abScalingFactor2 = -pBy2 - tmpSqrt;

        PVector p1 = new PVector(
                (float)(pointA.x - baX * abScalingFactor1),
                (float)(pointA.y - baY * abScalingFactor1)
        );
        if (disc == 0) { // abScalingFactor1 == abScalingFactor2
            return new PVector[]{p1};
        }
        PVector p2 = new PVector(
                (float)(pointA.x - baX * abScalingFactor2),
                (float)(pointA.y - baY * abScalingFactor2)
        );
        return new PVector[]{p1, p2};
    }

    /**
     * @param s1 First point on 1 line
     * @param s2 Second point on 1 line
     * @param d1 First point on 2 line
     * @param d2 Second point on 2 line
     * @return Point of intersection
     */
    public static PVector lineLineIntersection(PVector s1, PVector s2, PVector d1, PVector d2) {

        double a1 = s2.y - s1.y;
        double b1 = s1.x - s2.x;
        double c1 = a1 * s1.x + b1 * s1.y;

        double a2 = d2.y - d1.y;
        double b2 = d1.x - d2.x;
        double c2 = a2 * d1.x + b2 * d1.y;

        double delta = a1 * b2 - a2 * b1;
        return new PVector( (float) ((b2 * c1 - b1 * c2) / delta), (float)((a1 * c2 - a2 * c1) / delta));

    }

    /**
     * @param p1 Point 1 on parabola
     * @param p2 Point 2 on parabola
     * @param p3 Point 3 on parabola
     * @return A,B,C unknowns for this parabola
     */
    public static PVector getParabolaVertex(PVector p1, PVector p2, PVector p3){
        double denom = (p1.x - p2.x)*(p1.x - p3.x)*(p2.x - p3.x);
        PVector result = new PVector();
        result.x = (float) ((p3.x * (p2.y - p1.y) + p2.x * (p1.y - p3.y) + p1.x * (p3.y - p2.y))/denom);
        result.y = (float) (((p3.x*p3.x) * (p1.y - p2.y) + (p2.x*p2.x) * (p3.y - p1.y) + (p1.x*p1.x) * (p2.y - p3.y))/denom);
        result.z = (float) ((p2.x * p3.x * (p2.x - p3.x) * p1.y + p3.x * p1.x * (p3.x - p1.x) * p2.y + p1.x * p2.x * (p1.x - p2.x) * p3.y)/denom);
        return result;
    }

    /**
     * @param p1 Point 1 on parabola
     * @param p2 Point 2 on parabola
     * @param p3 Point 3 on parabola
     * @param x point on X axis
     * @return Y point on parabola
     */
    public static float getParabolaYPoint(PVector p1, PVector p2, PVector p3, float x){
        PVector parabola = Geometry.getParabolaVertex(p1, p2, p3);
        return (parabola.x * (x*x)) + (parabola.y*x) + parabola.z;
    }
}
