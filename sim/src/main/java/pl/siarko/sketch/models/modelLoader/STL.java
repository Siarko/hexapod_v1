package pl.siarko.sketch.models.modelLoader;

import processing.core.PApplet;
import processing.core.PShape;
import processing.core.PVector;

import java.awt.*;
import java.io.ByteArrayInputStream;
import java.io.DataInputStream;
import java.io.IOException;
import java.io.UncheckedIOException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.util.ArrayDeque;

import static processing.core.PApplet.*;

public class STL {

    PShape shape;
    PVector bb = new PVector();
    PVector minCoords = new PVector();

    public STL(PApplet sketch, String filename, byte[] data) {
        this(sketch, filename, data, new Color(255,255,255));
    }
    public STL(PApplet sketch, String filename, byte[] data, Color color) {
        ArrayDeque<PVector> vertices = this.loadASCII(new String(data, StandardCharsets.US_ASCII).split("\\R"));

        if(vertices.size() == 0){
            vertices = this.loadBinary(filename, data);
            println(filename, " loaded as a binary file");
        }else{
            println(filename, " loaded as ASCII file");
        }

        shape = sketch.createShape();
        shape.beginShape(PApplet.TRIANGLES);
        shape.noStroke();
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

    private ArrayDeque<PVector> loadBinary(String filename, byte[] data){
        // Binary STL: 80 byte header, 4 byte triangle count, 50 bytes per triangle
        if(data.length < 84){
            throw new IllegalArgumentException(filename + " is neither ASCII STL nor binary STL (too short)");
        }
        long triangles = Integer.toUnsignedLong(ByteBuffer.wrap(data, 80, 4).order(ByteOrder.LITTLE_ENDIAN).getInt());
        if(data.length < 84 + triangles * 50){
            throw new IllegalArgumentException(filename + " is truncated: header declares " + triangles
                    + " triangles but file has only " + data.length + " bytes");
        }
        try (DataInputStream input = new DataInputStream(new ByteArrayInputStream(data))) {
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
            return output;
        } catch (IOException e) {
            // Can't really happen when reading from memory
            throw new UncheckedIOException("Failed to parse binary STL " + filename, e);
        }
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
