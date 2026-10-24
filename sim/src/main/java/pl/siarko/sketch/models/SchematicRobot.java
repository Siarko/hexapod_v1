package pl.siarko.sketch.models;

import pl.siarko.robot.Frames;
import pl.siarko.robot.JointAngles;
import pl.siarko.robot.LegMount;
import pl.siarko.robot.RobotGeometry;
import pl.siarko.sketch.Config;
import processing.core.PApplet;

import java.awt.Color;

/**
 * The robot as lines instead of its STL parts (the Schematic checkbox, testing renders): the body outline through the
 * leg mounts with a triangle at the front, every leg in its colour (Config.colors, planner order LF LM LB RB RM RF)
 * from the mount to the coxa end, the knee and the foot, a dot on every joint. Drawn in the body frame (HexModel has
 * the body pose applied); no text, so it works in offscreen renders too.
 */
public final class SchematicRobot {

    private static final float LEG_WEIGHT = 6, BODY_WEIGHT = 3, JOINT = 9, FOOT = 14;
    private final float[] a = new float[3], b = new float[3];

    /** @param legs the joint angles of each leg, planner order */
    public void draw(PApplet sketch, JointAngles[] legs) {
        sketch.push();
        sketch.noLights();
        // the body: the outline through the mounts, the front (+y) marked
        sketch.stroke(230);
        sketch.strokeWeight(BODY_WEIGHT);
        sketch.noFill();
        sketch.beginShape();
        for (LegMount m : RobotGeometry.LEGS) {
            sketch.vertex(m.x, m.y, m.z);
        }
        sketch.endShape(PApplet.CLOSE);
        float front = 0;
        for (LegMount m : RobotGeometry.LEGS) {
            front = Math.max(front, m.y);
        }
        sketch.fill(230);
        sketch.triangle(-15, front - 10, 15, front - 10, 0, front + 20);
        for (int i = 0; i < legs.length && i < RobotGeometry.LEGS.length; i++) {
            drawLeg(sketch, RobotGeometry.LEGS[i], legs[i], Config.colors[i % Config.colors.length]);
        }
        sketch.pop();
    }

    private void drawLeg(PApplet sketch, LegMount mount, JointAngles j, Color c) {
        float cos = (float) Math.cos(j.coxa), sin = (float) Math.sin(j.coxa);
        float knee = RobotGeometry.COXA_LENGTH + RobotGeometry.FEMUR_LENGTH * (float) Math.cos(j.femur);
        float kneeZ = -RobotGeometry.FEMUR_LENGTH * (float) Math.sin(j.femur);
        float reach = knee + RobotGeometry.TIBIA_LENGTH * (float) Math.cos(j.femur + j.tibia);
        float footZ = kneeZ - RobotGeometry.TIBIA_LENGTH * (float) Math.sin(j.femur + j.tibia);
        float[][] points = {
                {0, 0, 0},
                {RobotGeometry.COXA_LENGTH * cos, RobotGeometry.COXA_LENGTH * sin, 0},
                {knee * cos, knee * sin, kneeZ},
                {reach * cos, reach * sin, footZ},
        };
        sketch.stroke(c.getRed(), c.getGreen(), c.getBlue());
        for (int k = 0; k < points.length; k++) {
            Frames.legToBody(mount, points[k][0], points[k][1], points[k][2], b);
            if (k > 0) {
                sketch.strokeWeight(LEG_WEIGHT);
                sketch.line(a[0], a[1], a[2], b[0], b[1], b[2]);
            }
            sketch.strokeWeight(k == points.length - 1 ? FOOT : JOINT);
            sketch.point(b[0], b[1], b[2]);
            System.arraycopy(b, 0, a, 0, 3);
        }
    }
}
