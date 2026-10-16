package pl.siarko.sketch.models.modelLoader;

import processing.core.PApplet;
import processing.core.PShape;
import processing.core.PVector;

import java.awt.*;
import java.io.DataInputStream;
import java.io.FileInputStream;
import java.io.IOException;
import java.util.ArrayDeque;

import static processing.core.PApplet.*;

public class STL {

    PShape shape;
    PVector bb = new PVector();
    PVector minCoords = new PVector();

    public STL(PApplet sketch, String filename) {
        this(sketch, filename, new Color(255,255,255));
    }
    public STL(PApplet sketch, String filename, Color color) {
        ArrayDeque<PVector> vertices = this.loadASCII(sketch.loadStrings(filename));

        if(vertices.size() == 0){
            try {
                FileInputStream fis = new FileInputStream(sketch.sketchPath(filename));
                vertices = this.loadBinary(new DataInputStream(fis));
                println(filename, " loaded as a binary file");
            } catch (IOException e) {
                System.out.println("IOException : " + e);
            }

        }else{
            println(filename, " loaded as ASCII file");
        }

        shape = sketch.createShape();
        shape.beginShape(PApplet.TRIANGLES);
        shape.noStroke();
        assert vertices != null;
        for (PVector vertex : vertices) {
            float x, y, z;
            x = vertex.x-minCoords.x;
            z = vertex.z-minCoords.z;
            y = vertex.y-minCoords.y;
            shape.fill(color.getRed(), color.getGreen(), color.getBlue());
            shape.vertex(x,y,z);
            processBB(x,y,z);
        }
        shape.endShape();

    }

    public PShape getShape(){
        return this.shape;
    }

    private ArrayDeque<PVector> loadBinary(DataInputStream input){
        try {
            ArrayDeque<PVector> output = new ArrayDeque<>();
            int vertices;
            byte[] header = new byte[80];
            byte[] b4 = new byte[4];
            byte[] attribute = new byte[2];
            byte[] normal = new byte[12];
            input.read(header);  //read header and throw away
            input.read(b4);
            float X,Y,Z;
            boolean minSet = false;
            vertices = unhex((hex(b4[3]) + hex(b4[2]) + hex(b4[1]) + hex(b4[0]))); //again this endianity
            for (int i = 0; i < vertices; i++) {
                input.read(normal); //ignore surface normals
                for (int j = 0; j < 3; j++) {
                    input.read(b4);
                    X = annoyingEndian(b4);
                    input.read(b4);
                    Y = annoyingEndian(b4);
                    input.read(b4);
                    Z = annoyingEndian(b4);
                    output.add(new PVector(X,Y,Z));
                    if(!minSet){
                        minSet = true;
                        setMinCoords(X,Y,Z);
                    }
                    processMinCoords(X,Y,Z);
                }
                input.read(attribute); //ignore attribute
            }
            input.close();
            return output;
        } catch (IOException e) {
            System.out.println("IOException : " + e);
        }
        return null;
    }

    private ArrayDeque<PVector> loadASCII(String[] lines){
        int p;
        String sub;
        float X,Y,Z;
        ArrayDeque<PVector> output = new ArrayDeque<>();
        boolean minSet = false;
        for (String line : lines) {
            p = line.indexOf("vertex");
            if (p > -1) {
                sub = line.substring(p + 7);
                String[] list = split(sub, ' ');
                X = Float.parseFloat(list[0]);
                Y = Float.parseFloat(list[1]);
                Z = Float.parseFloat(list[2]);
                output.add(new PVector(X,Y,Z));
                if(!minSet){
                    minSet = true;
                    setMinCoords(X,Y,Z);
                }
                processMinCoords(X,Y,Z);
            }
        }
        return output;
    }

    private void processMinCoords(float x, float y, float z){
        if(this.minCoords.x > x){ this.minCoords.x = x;}
        if(this.minCoords.y > y){ this.minCoords.y = y;}
        if(this.minCoords.z > z){ this.minCoords.z = z;}
    }

    private void setMinCoords(float x, float y, float z){
        this.minCoords.set(x,y,z);
    }

    private void processBB(float x, float y, float z){
        if(this.bb.x < x){ this.bb.x = x;}
        if(this.bb.y < y){ this.bb.y = y;}
        if(this.bb.z < z){ this.bb.z = z;}
    }

    public PVector getBB(){
        return this.bb;
    }

    private Float annoyingEndian(byte[] b) {
        return Float.intBitsToFloat(unhex((hex(b[3]) + hex(b[2]) + hex(b[1]) + hex(b[0]))));
    }
}
