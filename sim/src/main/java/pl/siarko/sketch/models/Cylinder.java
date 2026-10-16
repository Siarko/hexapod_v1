package pl.siarko.sketch.models;

import processing.core.PApplet;

public class Cylinder extends DrawableModel{

    private int resolution = 32;

    private boolean initialized = false;
    private float[] tubeX;
    private float[] tubeY;

    private int radius = 10;
    private int height = 20;

    public Cylinder(PApplet sketch){
        super(sketch);
    }

    public Cylinder(PApplet sketch, int resolution){
        this(sketch);
        this.resolution = resolution;
    }

    public Cylinder setHeight(int height){
        this.height = height/2;
        return this;
    }

    public Cylinder setRadius(int radius){
        this.radius = radius;
        return this;
    }

    private void init(){
        if(this.initialized){ return; }
        this.tubeX = new float[resolution];
        this.tubeY = new float[resolution];
        float angle = 360.0f / this.resolution;
        for(int i = 0; i < resolution; i++){
            this.tubeX[i] = (float)Math.cos(PApplet.radians(i * angle));
            this.tubeY[i] = (float)Math.sin(PApplet.radians(i * angle));
        }
    }

    public void draw(){
        init();
        sketch.stroke(0);
        sketch.beginShape(PApplet.QUAD_STRIP);
        for(int i = 0; i < resolution; i++){
            float x = tubeX[i] * radius;
            float z = tubeY[i] * radius;
            sketch.vertex(x, -height, z);
            sketch.vertex(x, height, z);
        }
        float x = tubeX[0]*radius;
        float z = tubeY[0]*radius;
        sketch.vertex(x, -height, z);
        sketch.vertex(x, height, z);
        sketch.endShape();

        sketch.noStroke();
        drawCircle(-height);
        drawCircle(height);
    }

    private void drawCircle(int y){
        sketch.beginShape(PApplet.TRIANGLE_FAN);
        sketch.vertex(0, y, 0);
        for(int i = 0; i < resolution; i++){
            float x = tubeX[i] * radius;
            float z = tubeY[i] * radius;
            sketch.vertex(x, y, z);
        }
        float x = tubeX[0]*radius;
        float z = tubeY[0]*radius;
        sketch.vertex(x, y, z);
        sketch.endShape();
    }
}
