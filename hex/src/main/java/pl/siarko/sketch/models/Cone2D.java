package pl.siarko.sketch.models;

import processing.core.PApplet;

public class Cone2D extends DrawableModel{

    private float angle;
    private float radius;
    private int resolution;

    public Cone2D(PApplet sketch) {
        super(sketch);
        angle = 90;
    }

    @Override
    public void draw() {
        sketch.beginShape(PApplet.TRIANGLE_FAN);
        sketch.vertex(0,0,0);

        sketch.endShape();
    }

    public void setAngle(float angle) {
        this.angle = angle;
    }

    public void setRadius(float radius) {
        this.radius = radius;
    }
}
