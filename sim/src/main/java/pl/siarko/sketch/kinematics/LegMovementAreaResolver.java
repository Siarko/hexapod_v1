package pl.siarko.sketch.kinematics;

import pl.siarko.sketch.util.Geometry;
import processing.core.PVector;

import java.util.ArrayList;

import static pl.siarko.robot.RobotGeometry.*;

public class LegMovementAreaResolver {

    //These constants can be pre-calculated since they relay on physical limitations (Leg lengths and servo angles)
    final private double TIBIA_SQARED = Math.pow(TIBIA_LENGTH, 2);
    final private double FEMUR_TIBIA_SQUARED = Math.pow(FEMUR_LENGTH+TIBIA_LENGTH,2);
    final private double MIN_LEG_LENGTH = Math.sqrt(Math.pow(FEMUR_LENGTH, 2)+TIBIA_SQARED - 2*FEMUR_LENGTH*TIBIA_LENGTH*Math.cos(Math.PI-SERVO_RANGE));
    final private double MIN_LEG_LENGTH_SQUARED = Math.pow(MIN_LEG_LENGTH, 2);
    final private double ROTATED_FEMUR_OFFSET_X = COXA_LENGTH+Math.cos(SERVO_RANGE/2)*FEMUR_LENGTH;
    final private double ROTATED_FEMUR_OFFSET_Y = Math.sin(SERVO_RANGE/2)*FEMUR_LENGTH;
    final private double MZ1 = -Math.sin(SERVO_RANGE/2)*TIBIA_LENGTH - Math.sin(-SERVO_RANGE/2)*FEMUR_LENGTH;
    final private double MZ2 = ROTATED_FEMUR_OFFSET_Y + Math.sqrt(Math.pow(TIBIA_LENGTH,2)- Math.pow(ROTATED_FEMUR_OFFSET_X,2));
    final private double MZO = (float) (Math.sin(SERVO_RANGE / 2) * FEMUR_LENGTH);


    /**
     * @param height
     * @return
     */
    public PVector getLengthBounds(float height){
        return this.getLengthBounds(height, 0);
    }
    /**
     * @param height Z position where 0 os level and negative values are below hexapod plane
     * @return Vector with X -> Minimal and Y -> Maximal lengths from (0,0)
     * Kind of ugly but I've just used preexisting object with multiple float fields.
     * It's a bunch of trigonometry to figure out bounding box for each height of the leg in one plane (y=0)
     */
    public PVector getLengthBounds(float height, float topOffset){
        PVector result = new PVector();
        //All math is semi optimized so no explanations here
        double TARGET_HEIGHT_SQUARED = Math.pow(height, 2);

        float minX, maxX;
        if(height > MZ1-topOffset){
            //AREA 1
            if(height > MZO-topOffset && height < MZO){
                minX = (float) (TIBIA_LENGTH+COXA_LENGTH+(Math.cos(SERVO_RANGE/2)*FEMUR_LENGTH));
            }else{
                float conditionedOffset = (height > MZO?0:topOffset);
                minX = (float) (Math.sqrt(TIBIA_SQARED - Math.pow(height - ROTATED_FEMUR_OFFSET_Y+conditionedOffset, 2)) + ROTATED_FEMUR_OFFSET_X);
            }
            float conditionedOffset = (height > -topOffset/2) ? topOffset : 0;
            maxX = (float) (COXA_LENGTH + Math.sqrt(Math.pow(FEMUR_LENGTH + TIBIA_LENGTH, 2) - Math.pow(Math.abs(height+conditionedOffset), 2)));
            if(maxX < minX){
                maxX = minX;
            }
        }else if(height > -MIN_LEG_LENGTH-topOffset){
            //AREA 2
            minX = COXA_LENGTH+(float) Math.sqrt(MIN_LEG_LENGTH_SQUARED - TARGET_HEIGHT_SQUARED);
            maxX = (float) (COXA_LENGTH+Math.sqrt(FEMUR_TIBIA_SQUARED - TARGET_HEIGHT_SQUARED));
        }else if(height > -MZ2) {
            //AREA 4
            minX = 0;
            maxX = (float) (COXA_LENGTH+Math.sqrt(FEMUR_TIBIA_SQUARED - TARGET_HEIGHT_SQUARED));
        }else{
            //AREA 5
            double xFar = ROTATED_FEMUR_OFFSET_X+Math.sqrt(TIBIA_SQARED - Math.pow(-height-ROTATED_FEMUR_OFFSET_Y, 2));
            minX = (float) (ROTATED_FEMUR_OFFSET_X-(xFar-ROTATED_FEMUR_OFFSET_X));
            maxX = (float) xFar;
        }
        result.x = minX;
        result.y = maxX;
        return result;
    }

    public PVector getBorderByVector(PVector border, PVector normal, PVector target){
        return this.getBorderByVector(border, normal, target, -SERVO_RANGE/2, SERVO_RANGE/2);
    }

    /**
     *
     * @param border Border vector (x -> min, y -> max) see this.getLengthBounds() Method
     * @param normal Normal direction vector
     * @param target Current target point (leg end position)
     * @return PVector|null <- single point of intersection or null if target is outside BoundingBox
     */
    public PVector getBorderByVector(PVector border, PVector normal, PVector target, float topAngle, float bottomAngle) {
        ArrayList<PVector> intersections = new ArrayList<>();
        // Can be precalculated
        final float MAX_SERVO_ANGLE_DIV = SERVO_RANGE/2;

        //For initial check of heading towards target (if heading is opposite, we can not use this intersection)
        boolean normalHeadingPositive = normal.heading() >= 0;
        //Used for creating first line to intersect with (from target towards direction)
        PVector targetOffset = new PVector(target.x + normal.x, target.y + normal.y);
        //Minimal and Maximal angles of arcs (for validation of arc intersections)
        PVector minTopBorderVectorRotated = new PVector(border.x, 0).rotate(topAngle);
        PVector maxTopBorderVectorRotated = new PVector(border.y, 0).rotate(topAngle);
        PVector minBottomBorderVectorRotated = new PVector(border.x, 0).rotate(bottomAngle);
        PVector maxBottomBorderVectorRotated = new PVector(border.y, 0).rotate(bottomAngle);
        //top and bottom straight lines intersections
        PVector topLineIntersection = Geometry.lineLineIntersection(target, targetOffset, minTopBorderVectorRotated, maxTopBorderVectorRotated);
        PVector bottomLineIntersection = Geometry.lineLineIntersection(target, targetOffset, minBottomBorderVectorRotated, maxBottomBorderVectorRotated);
        //Target vector without Z value (for magnitude calc reasons)
        PVector XYTarget = new PVector(target.x, target.y);

        //Top line boundary check
        if (
                normal.dot(new PVector().set(topLineIntersection).sub(XYTarget)) > 0 &&
                        inLine(minTopBorderVectorRotated, maxTopBorderVectorRotated, topLineIntersection)
        ) {
            intersections.add(topLineIntersection);
        }
        //Bottom line boundary check
        if (
                normal.dot(new PVector().set(bottomLineIntersection).sub(XYTarget)) > 0 &&
                        inLine(minBottomBorderVectorRotated, maxBottomBorderVectorRotated, bottomLineIntersection)
        ) {
            intersections.add(bottomLineIntersection);
        }

        double intersectionDirectionAngle;
        //Big outside arc (lots of checks because there may be 2 intersections)
        PVector[] outsideArcIntersections = Geometry.lineCircleIntersection(target, targetOffset, new PVector(), border.y);
        if (outsideArcIntersections != null) {
            intersectionDirectionAngle = Math.atan2(outsideArcIntersections[0].y, outsideArcIntersections[0].x);
            if (
                    normal.dot(new PVector().set(outsideArcIntersections[0]).sub(XYTarget)) > 0 &&
                            intersectionDirectionAngle < bottomAngle && intersectionDirectionAngle > topAngle
            ) {
                intersections.add(outsideArcIntersections[0]);
            }
            if (outsideArcIntersections.length == 2) {
                intersectionDirectionAngle = Math.atan2(outsideArcIntersections[1].y, outsideArcIntersections[1].x);
                if (
                        normal.dot(new PVector().set(outsideArcIntersections[1]).sub(XYTarget)) > 0 &&
                                intersectionDirectionAngle < bottomAngle && intersectionDirectionAngle > topAngle
                ) {
                    intersections.add(outsideArcIntersections[1]);
                }
            }
        }
        //if small arc even exists
        PVector[] insideArcIntersections = Geometry.lineCircleIntersection(target, targetOffset, new PVector(), border.x);
        if (insideArcIntersections != null) {
            intersectionDirectionAngle = Math.atan2(insideArcIntersections[0].y, insideArcIntersections[0].x);
            if (
                    normal.dot(new PVector().set(insideArcIntersections[0]).sub(XYTarget)) > 0 &&
                            intersectionDirectionAngle < bottomAngle && intersectionDirectionAngle > topAngle
            ) {
                intersections.add(insideArcIntersections[0]);
            }
            if (insideArcIntersections.length == 2) {
                intersectionDirectionAngle = Math.atan2(insideArcIntersections[1].y, insideArcIntersections[1].x);
                if (
                        normal.dot(new PVector().set(insideArcIntersections[1]).sub(XYTarget)) > 0 &&
                                intersectionDirectionAngle < bottomAngle && intersectionDirectionAngle > topAngle) {
                    intersections.add(insideArcIntersections[1]);
                }
            }
        }

        PVector result = null;
        //Final intersection verification - closest one is the one. Use simple squared direction measurement. Because speed
        double finalDistanceSqr = 0;
        for (PVector intersection : intersections) {
            double newDistance = Math.pow(intersection.x-target.x, 2) + Math.pow(intersection.y-target.y,2);
            if(result == null || newDistance < finalDistanceSqr){
                result = intersection;
                finalDistanceSqr = newDistance;
            }
        }
        //Result is null only if incorrect target is given - it's outside of boundaries
        //This case intersections are still found but angle check if failed for all of them
        return result;
    }

    /**
     * @param A One point of segment
     * @param B Second point of segment
     * @param point
     * @return if point is between lines
     */
    public boolean inLine(PVector A, PVector B, PVector point) {
        float abDist = (A.x-B.x)*(A.x-B.x) + (A.y-B.y)*(A.y-B.y);
        if((A.x-point.x)*(A.x-point.x) + (A.y-point.y)*(A.y-point.y) > abDist){
            return false;
        }
        return ((B.x-point.x)*(B.x-point.x) + (B.y-point.y)*(B.y-point.y) <= abDist);
    }
}
