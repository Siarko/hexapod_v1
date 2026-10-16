package pl.siarko.iktests;

import controlP5.ControlP5;
import controlP5.Slider;
import pl.siarko.sketch.kinematics.FK;
import pl.siarko.sketch.kinematics.IK;
import pl.siarko.sketch.util.Geometry;
import processing.core.PApplet;
import processing.core.PVector;
import processing.event.MouseEvent;

import javax.swing.*;
import java.util.ArrayList;

import static pl.siarko.sketch.Config.*;

public class IkTest extends PApplet {

    public static void main(String[] args) {
        String[] processingArgs = {"IkTest"};
        IkTest test = new IkTest();
        PApplet.runSketch(processingArgs, test);
    }

    public PVector translation = new PVector(200, 400, 0.5f);
    public PVector targetPoint = new PVector(FEMUR_L + TIBIA_L, 0f, 0);
    public PVector jointAngles = new PVector(0, 0, 0);

    public IK ik = new IK();
    public FK fk = new FK();
    public float maxZ = 0;
    public float minZ = 0;

    public final int topW = 400;
    public final int topH = topW;

    public final int dirViewW = 200;
    public final int dirViewH = 200;

    public PVector directionVector = new PVector(1, 0);

    public ControlP5 cp5;

    public final int TOP_BOUND_OFFSET = 30;

    public void settings() {
        size(1200, 800, P2D);
    }

    public void setup() {
        this.cp5 = new ControlP5(this);
        this.cp5.setAutoDraw(false);
        this.cp5.addSlider(
                "TopAngle",
                PApplet.radians(10),
                PApplet.radians(180),
                PApplet.radians(100),
                width-topW, topH+dirViewH+10, topW, 20
                );
        this.cp5.addSlider(
                "BottomAngle",
                PApplet.radians(10),
                PApplet.radians(180),
                PApplet.radians(100),
                width-topW, topH+dirViewH+40, topW, 20
        );

        this.ik.setCoxaLength(COXA_L);
        this.ik.setFemurLength(FEMUR_L);
        this.ik.setTibiaLength(TIBIA_L);

        /* Calculate minimum Z position*/
        this.fk.setCoxaLength(COXA_L);
        this.fk.setTibiaLength(TIBIA_L);
        this.fk.setFemurLength(FEMUR_L);
        this.maxZ = this.fk.calculate(new PVector(0, -MAX_SERVO_ANGLE / 2, MAX_SERVO_ANGLE)).z;
        this.minZ = this.fk.calculate(new PVector(0, MAX_SERVO_ANGLE / 2, 0)).z;
    }


    int circleSize = 15, strokeW = 5;

    float minL = 850;
    float maxL = COXA_L + FEMUR_L + TIBIA_L;

    public void draw() {
        background(0);


        //CALCULATE FOR NEW TARGET POINT
        IK.IKResult newAngles = this.ik.calculate(targetPoint);
        //CHECK IF NEW ANGLES ARE POSSIBLE TO REACH
        if (!Float.isNaN(newAngles.getAngleFemur()) && (Math.abs(newAngles.getAngleFemur()) <= MAX_SERVO_ANGLE / 2)) {
            this.jointAngles.y = newAngles.getAngleFemur();
        }
        if (!Float.isNaN(newAngles.getAngleTibia()) && (Math.abs(newAngles.getAngleTibia() - 1.26536371f) <= MAX_SERVO_ANGLE / 2)) {
            this.jointAngles.z = newAngles.getAngleTibia();
        }


        PVector target = this.fk.calculate(this.jointAngles);

        //SCALE AND TRANSLATE ACCORDING TO MOUSE MOVED PLANE
        push();
        translate(translation.x, translation.y);
        scale(translation.z);

        //DRAW COORDINATE SYSTEM
        strokeWeight(1);
        stroke(255);
        line(-200, 0, 1000, 0);
        line(0, -1000, 0, 1000);

        //DRAW COORDINATE SYSTEM 0,0 POINT
        fill(200, 0, 0);
        stroke(200, 0, 0);
        circle(0, 0, circleSize);

        //CACULATE FORWARD KINEMATICS -> TIBIA LOCATION
        PVector fkresult = this.fk.calculate(this.jointAngles);
        PVector femurLocation = new PVector(FEMUR_L, 0);
        femurLocation.rotate(this.jointAngles.y);
        femurLocation.x += COXA_L;

        //CALCULATE MINIMAL BENT LEG LENGTH
        float angle = (float) (Math.PI - MAX_SERVO_ANGLE);
        float minLength = (float) Math.sqrt(Math.pow(FEMUR_L, 2) + Math.pow(TIBIA_L, 2) - 2 * FEMUR_L * TIBIA_L * Math.cos(angle));

        stroke(0, 200, 30);
        fill(0, 200, 30);

        float offset = TOP_BOUND_OFFSET;

        //DRAW MOVEMENT BORDER ARCS
        {
            noFill();
            stroke(255, 0, 0);
            //MAXIMUM - OUTSIDE
            final float OUTSIDE_MEET_ANGLE = PI / 2 - (PI - MAX_SERVO_ANGLE) / 2;
            arc(COXA_L, 0, 2 * (FEMUR_L + TIBIA_L), 2 * (FEMUR_L + TIBIA_L), -MAX_SERVO_ANGLE / 2, OUTSIDE_MEET_ANGLE, OPEN);
            float ox = (float) (Math.cos(MAX_SERVO_ANGLE / 2) * FEMUR_L);
            float a = COXA_L + ox;
            float asq = (float) Math.pow(a, 2), csq = (float) Math.pow(TIBIA_L, 2);
            float bsq = csq - asq;
            float ang = (float) Math.acos((asq + csq - bsq) / (2 * a * TIBIA_L));
            float oy = (float) (Math.sin(MAX_SERVO_ANGLE / 2) * FEMUR_L);
            arc(COXA_L + ox, oy, TIBIA_L * 2, TIBIA_L * 2, OUTSIDE_MEET_ANGLE, PI - ang, OPEN);
            float minZ = (float) (oy + Math.sqrt(Math.pow(TIBIA_L, 2) - Math.pow(COXA_L + ox, 2))); //height for last outside arc
            noFill();
            stroke(0,255, 50);
            arc(COXA_L, offset, 2 * (FEMUR_L + TIBIA_L), 2 * (FEMUR_L + TIBIA_L), -MAX_SERVO_ANGLE / 2, 0, OPEN);

            //MINIMUM - INSIDE
            stroke(255, 0, 0);
            ox = (float) (Math.cos(-MAX_SERVO_ANGLE / 2) * FEMUR_L);
            oy = (float) (Math.sin(-MAX_SERVO_ANGLE / 2) * FEMUR_L);
            arc(COXA_L + ox, oy, TIBIA_L * 2, TIBIA_L * 2, -MAX_SERVO_ANGLE / 2, PI / 2 - (PI - MAX_SERVO_ANGLE) / 2, OPEN);
            arc(COXA_L, 0, minLength * 2, minLength * 2, PI/5, PI - ang);
            stroke(0,255, 50);
            arc(COXA_L + ox, oy+offset, TIBIA_L * 2, TIBIA_L * 2, 0, PI / 2 - (PI - MAX_SERVO_ANGLE) / 2, OPEN);
            arc(COXA_L, offset, minLength * 2, minLength * 2, PI/5, PI - ang);
        }

        PVector minMax = this.getBorder(target.z, offset);

        fill(255, 0, 0);
        circle(minMax.x, -target.z, 15);
        fill(0, 255, 0);
        circle(minMax.y, -target.z, 15);


        //FEMUR LEG PART
        stroke(255);
        strokeWeight(2);
        fill(255, 255, 255);
        stroke(255, 255, 255);
        line(0, 0, COXA_L, 0);
        line(COXA_L, 0, femurLocation.x, femurLocation.y);
        fill(200, 0, 0);
        stroke(200, 0, 0);
        circle(COXA_L, 0, circleSize);
        circle(femurLocation.x, femurLocation.y, circleSize);

        //TIBIA LEG PART
        stroke(255);
        strokeWeight(2);
        line(femurLocation.x, femurLocation.y, fkresult.x, -fkresult.z);
        fill(200, 0, 0);
        stroke(20, 0, 0);
        circle(fkresult.x, -fkresult.z, circleSize);

        //MOVEMENT ARCS ON JOINTS
        strokeWeight(0);
        stroke(0, 100, 100, 100);
        fill(0, 100, 100, 100);
        arc(COXA_L, 0, 200, 200, -MAX_SERVO_ANGLE / 2, MAX_SERVO_ANGLE / 2, PIE);
        float tibiaOffset = -1.26536371f - this.jointAngles.y;
        arc(femurLocation.x, femurLocation.y, 200, 200, -MAX_SERVO_ANGLE / 2 - tibiaOffset, MAX_SERVO_ANGLE / 2 - tibiaOffset, PIE);


        pop();

        push();
        this.drawTopView();
        pop();

        push();
        this.drawDirectionVectorView();
        pop();

        text("Rotation Femur " + degrees(this.jointAngles.y), 10, 30);
        text("Rotation Tibia " + degrees(this.jointAngles.z), 10, 40);

        this.cp5.draw();

    }

    public void mouseWheel(MouseEvent event) {
        float e = event.getCount();
        if (mouseX > width - topW && mouseY < topH + dirViewH) {
            //top view
            return;
        }
        if (translation.z < 1) {
            translation.z -= 0.1 * e;
        } else if (translation.z - e < 1) {
            translation.z = 0.9f;
        } else {
            translation.z -= e;
        }
        System.out.println(translation);
    }


    public void mouseDragged() {
        //Top view
        if (mouseX > width - topW && mouseY < topH) {
            //top view
            float x = mouseX - (width - topW/2);
            this.targetPoint.x = map(x, -topW/2, topW/2, -MAX_LEG_LEN, COXA_L + FEMUR_L + TIBIA_L);
            this.targetPoint.y = map(mouseY, 0, topH, -MAX_LEG_LEN, MAX_LEG_LEN);
            return;
        } else if (mouseX > width - dirViewW && mouseY < topH + dirViewH) {
            //direction knob
            float x = mouseX - (width - dirViewW / 2f);
            float y = mouseY - (topH + dirViewH / 2f);
            this.directionVector.set(x, y).normalize();
            return;
        }

        //main side view render
        if (mouseButton == LEFT && mouseX < width-topW-10) {
            float x = (mouseX - translation.x) * (1 / translation.z);
            float y = (mouseY - translation.y) * (1 / translation.z);
            double angle = Math.atan2(targetPoint.y, targetPoint.x);
            this.targetPoint.x = (float) Math.cos(angle) * x;
            this.targetPoint.y = (float) (Math.sin(angle) * x);
            this.targetPoint.z = -y;
        }
        //pan
        if (mouseButton == RIGHT) {
            translation.x -= (pmouseX - mouseX);
            translation.y -= (pmouseY - mouseY);
        }
    }

    public PVector getBorder(float height, float topOffset) {
        PVector result = new PVector();
        //ASSUMING TARGET Z COORDINATE IS VERTICAL HEIGHT
        // STATICALLY CALCULATED BEFORE EXECUTION
        double TIBIA_SQARED = Math.pow(TIBIA_L, 2);
        double FEMUR_TIBIA_SQUARED = Math.pow(FEMUR_L + TIBIA_L, 2);
        double MIN_LEG_LENGTH = Math.sqrt(Math.pow(FEMUR_L, 2) + TIBIA_SQARED - 2 * FEMUR_L * TIBIA_L * Math.cos(Math.PI - MAX_SERVO_ANGLE));
        double MIN_LEG_LENGTH_SQUARED = Math.pow(MIN_LEG_LENGTH, 2);
        double ROTATED_FEMUR_OFFSET_X = COXA_L + Math.cos(MAX_SERVO_ANGLE / 2) * FEMUR_L;
        double ROTATED_FEMUR_OFFSET_Y = Math.sin(MAX_SERVO_ANGLE / 2) * FEMUR_L;
        double MZ1 = -Math.sin(MAX_SERVO_ANGLE / 2) * TIBIA_L - Math.sin(-MAX_SERVO_ANGLE / 2) * FEMUR_L;
        double MZ2 = ROTATED_FEMUR_OFFSET_Y + Math.sqrt(Math.pow(TIBIA_L, 2) - Math.pow(ROTATED_FEMUR_OFFSET_X, 2));

        MZ1 -= topOffset;
        //DYNAMIC VALUES

        double TARGET_HEIGHT_SQUARED = Math.pow(height, 2);

        float minimalX, maximalX;
        if (height > MZ1) { //AREA from top to first inner bend
            float MZO = (float) (Math.sin(MAX_SERVO_ANGLE / 2) * FEMUR_L);
            //AREA 1
            if(height > MZO-topOffset && height < MZO){
                //straight line from inner first bend to offset
                minimalX = (float) (TIBIA_L+COXA_L+(Math.cos(MAX_SERVO_ANGLE/2)*FEMUR_L));
            }else{
                //only up to first inner bend
                float conditionedOffset = (height > MZO?0:topOffset);
                minimalX = (float) (Math.sqrt(TIBIA_SQARED - Math.pow(height - ROTATED_FEMUR_OFFSET_Y+conditionedOffset, 2)) + ROTATED_FEMUR_OFFSET_X);
            }
            float conditionedOffset = (height > -topOffset/2) ? topOffset : 0;
            maximalX = (float) (COXA_L + Math.sqrt(Math.pow(FEMUR_L + TIBIA_L, 2) - Math.pow(Math.abs(height+conditionedOffset), 2)));
            if(maximalX < minimalX){
                maximalX = minimalX;
            }
        } else if (height > -MIN_LEG_LENGTH-topOffset) {
            minimalX = COXA_L + (float) (Math.sqrt(MIN_LEG_LENGTH_SQUARED - Math.pow(height+topOffset, 2)));
            //AREA 2
            maximalX = (float) (COXA_L + Math.sqrt(FEMUR_TIBIA_SQUARED - TARGET_HEIGHT_SQUARED));
        } else if (height > -MZ2) {
            //AREA 4
            minimalX = 0;
            maximalX = (float) (COXA_L + Math.sqrt(FEMUR_TIBIA_SQUARED - TARGET_HEIGHT_SQUARED));
        } else {
            //AREA 5
            double xFar = ROTATED_FEMUR_OFFSET_X + Math.sqrt(TIBIA_SQARED - Math.pow(-height - ROTATED_FEMUR_OFFSET_Y, 2));
            minimalX = (float) (ROTATED_FEMUR_OFFSET_X - (xFar - ROTATED_FEMUR_OFFSET_X));
            maximalX = (float) xFar;
        }
        result.x = minimalX;
        result.y = maximalX;
        return result;
    }

    public PVector getBorderByVector(PVector border, PVector normal, PVector target){
        return this.getBorderByVector(border, normal, target, -MAX_SERVO_ANGLE/2, MAX_SERVO_ANGLE/2);
    }

    /**
     * @param border Border vector (x -> min, y -> max) from getBorder Method
     * @param normal Normal direction vector
     * @param target Current target point (leg end position)
     */
    public PVector getBorderByVector(PVector border, PVector normal, PVector target, float topAngle, float bottomAngle) {
        ArrayList<PVector> intersections = new ArrayList<>();

        //border.x += 100;
        //border.y -= 100;
        //topAngle += PApplet.radians(10);
        //bottomAngle -= PApplet.radians(10);
        //TODO optimize for half_angle constant

        boolean normalHeadingPositive = normal.heading() >= 0;
        PVector targetOffset = new PVector(target.x + normal.x, target.y + normal.y);
        PVector minTopBorderVectorRotated = new PVector(border.x, 0).rotate(topAngle);
        PVector maxTopBorderVectorRotated = new PVector(border.y, 0).rotate(topAngle);
        PVector minBottomBorderVectorRotated = new PVector(border.x, 0).rotate(bottomAngle);
        PVector maxBottomBorderVectorRotated = new PVector(border.y, 0).rotate(bottomAngle);
        PVector topLineIntersection = Geometry.lineLineIntersection(target, targetOffset, minTopBorderVectorRotated, maxTopBorderVectorRotated);
        PVector bottomLineIntersection = Geometry.lineLineIntersection(target, targetOffset, minBottomBorderVectorRotated, maxBottomBorderVectorRotated);
        //Target vector without Z value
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
        //Big outside arc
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
        double finalDistanceSqr = 0;
        for (PVector intersection : intersections) {
            double newDistance = Math.pow(intersection.x-target.x, 2) + Math.pow(intersection.y-target.y,2);
            if(result == null || newDistance < finalDistanceSqr){
                result = intersection;
                finalDistanceSqr = newDistance;
            }
        }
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

    public void drawTopView() {
        //Move origin to top of top view window
        translate(width - topW, 0);
        //draw top view window
        fill(20, 20, 20);
        rect(0, 0, topW, topH);
        //move origin to center left
        translate(topW/2, topH / 2f);

        fill(255);
        stroke(255);
        strokeWeight(1);
        circle(0, 0, 5);
        line(-topW/2, 0, topW/2, 0);

        PVector border = this.getBorder(targetPoint.z, TOP_BOUND_OFFSET);
        float factor = (topW/2) / MAX_LEG_LEN;
        float lmin = map(border.x, 0, MAX_LEG_LEN, 0, topW/2);
        float lmax = map(border.y, 0, MAX_LEG_LEN, 0, topW/2);

        float topAngle = ((Slider)cp5.get("TopAngle")).getValue();
        float bottomAngle = ((Slider)cp5.get("BottomAngle")).getValue();

        noFill();
        //small arc
        arc(0, 0, lmin * 2, lmin * 2, -topAngle, bottomAngle);
        //big arc
        arc(0, 0, lmax * 2, lmax * 2, -topAngle, bottomAngle);
        PVector minTopVector = new PVector(lmin, 0).rotate(-topAngle);
        PVector maxTopVector = new PVector(lmax, 0).rotate(-topAngle);
        PVector minBottomVector = new PVector(lmin, 0).rotate(bottomAngle);
        PVector maxBottomVector = new PVector(lmax, 0).rotate(bottomAngle);
        //top line
        line(minTopVector.x, minTopVector.y, maxTopVector.x, maxTopVector.y);
        //bottom line
        line(minBottomVector.x, minBottomVector.y, maxBottomVector.x, maxBottomVector.y);

        circle(lmin, 0, 5);
        circle(lmax, 0, 5);
        fill(0, 255, 0);
        circle(
                map(targetPoint.x, -MAX_LEG_LEN, MAX_LEG_LEN, -topW/2, topW/2),
                map(targetPoint.y, -MAX_LEG_LEN, MAX_LEG_LEN, -topH / 2f, topH / 2f),
                5
        );

        // LINES FROM FUNCTIONS
        PVector borderPoint = this.getBorderByVector(border, this.directionVector, this.targetPoint, -topAngle, bottomAngle);
        if(borderPoint != null){
            fill(255,0,0);
            circle(borderPoint.x*factor, borderPoint.y*factor, 10);
        }else{
            this.getBorderByVector(border, this.directionVector, this.targetPoint, -topAngle, bottomAngle);
        }

    }

    public void drawDirectionVectorView() {
        translate(width - dirViewW, topH);

        fill(20, 20, 20);
        rect(0, 0, dirViewW, dirViewH);
        strokeWeight(1);
        stroke(100);
        line(0, 0, dirViewW, 0);

        translate(dirViewW / 2f, dirViewH / 2f);
        stroke(255);
        fill(90);
        circle(0, 0, dirViewW / 2f);
        double angle = Math.atan2(this.directionVector.y, this.directionVector.x);
        rotate((float) angle);
        line(0, 0, dirViewW / 2f - 10, 0);


    }
}
