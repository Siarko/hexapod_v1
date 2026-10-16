package pl.siarko.sketch.util;

import processing.core.PApplet;

public class Shape {

    public static void cylinder(PApplet sketch, float bottom, float top, float h, int sides)
    {
        sketch.pushMatrix();

        sketch.translate(0,h/2,0);

        float angle;
        float[] x = new float[sides+1];
        float[] z = new float[sides+1];

        float[] x2 = new float[sides+1];
        float[] z2 = new float[sides+1];

        //get the x and z position on a circle for all the sides
        for(int i=0; i < x.length; i++){
            angle = PApplet.TWO_PI / (sides) * i;
            x[i] = PApplet.sin(angle) * bottom;
            z[i] = PApplet.cos(angle) * bottom;
        }

        for(int i=0; i < x.length; i++){
            angle = PApplet.TWO_PI / (sides) * i;
            x2[i] = PApplet.sin(angle) * top;
            z2[i] = PApplet.cos(angle) * top;
        }

        //draw the bottom of the cylinder
        sketch.beginShape(PApplet.TRIANGLE_FAN);

        sketch.vertex(0,   -h/2,    0);

        for(int i=0; i < x.length; i++){
            sketch.vertex(x[i], -h/2, z[i]);
        }

        sketch.endShape();

        //draw the center of the cylinder
        sketch.beginShape(PApplet.QUAD_STRIP);

        for(int i=0; i < x.length; i++){
            sketch.vertex(x[i], -h/2, z[i]);
            sketch.vertex(x2[i], h/2, z2[i]);
        }

        sketch.endShape();

        //draw the top of the cylinder
        sketch.beginShape(PApplet.TRIANGLE_FAN);

        sketch.vertex(0,   h/2,    0);

        for(int i=0; i < x.length; i++){
            sketch.vertex(x2[i], h/2, z2[i]);
        }

        sketch.endShape();

        sketch.popMatrix();
    }
}
