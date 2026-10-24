package pl.siarko.sketch.models;

import processing.core.PApplet;
import processing.core.PVector;
import pl.siarko.sketch.models.set.ModelSet;

import java.awt.*;

public class HexBody extends DrawableModel{

    /**
     * The parts below are placed from the bottom plate up; the leg mounts (the coxa plane, z = 0) are where the coxa
     * servo sits between the thigh plates - the body is drawn this much lower (cleanup B23; set by eye, not measured)
     */
    private static final float BODY_Z = -14.5f;

    private ModelSet modelSet;

    private PVector position = new PVector();


    public HexBody(PApplet sketch){
        super(sketch);
        modelSet = new ModelSet(sketch);
    }

    /** The body's printed parts (coxa plane at z = 0 after BODY_Z); the four corner thigh plates turned by 45 deg */
    private static final StlPart[] PARTS = {
            StlPart.at("body_center", 0, 9, 21.5f, 0, 0, 90),
            StlPart.at("body_bottom", 0, 0, 0),
            StlPart.at("body_top", 0, -.5f, 29.5f, 0, 0, 180),
            StlPart.at("body_side_wall", -20, 0, 13, 90, 90, 0),
            StlPart.at("body_side_wall", 20, 0, 13, 90, 270, 0),
            StlPart.at("body_back_wall", 0, 55, 13, 90, 0, 0),
            StlPart.at("thigh_top", -43.5f, -0.5f, 27.5f),
            StlPart.at("thigh_top", 43.5f, -0.5f, 27.5f, 0, 0, 180),
            StlPart.at("thigh_bottom", 43.8f, 0, 7),
            StlPart.at("thigh_bottom", -43.8f, 0, 7, 0, 0, 180),
            StlPart.at("thigh_top", -32f, -65.5f, 27.5f, 0, 0, 45),
            StlPart.at("thigh_top", 32f, -65.5f, 27.5f, 0, 0, 45 + 90),
            StlPart.at("thigh_top", 32f, 65f, 27.5f, 0, 0, 45 + 180),
            StlPart.at("thigh_top", -32f, 65f, 27.5f, 0, 0, 45 + 270),
            StlPart.at("thigh_bottom", -32f, -65.5f, 7, 0, 0, 45 + 180),
            StlPart.at("thigh_bottom", 32f, -65.5f, 7, 0, 0, 45 + 270),
            StlPart.at("thigh_bottom", 32f, 65f, 7, 0, 0, 45),
            StlPart.at("thigh_bottom", -32f, 65f, 7, 0, 0, 45 + 90),
    };

    public void loadModels(){
        modelSet = StlPart.load(sketch, PARTS);
    }

    public void setPosition(PVector position){
        this.position = position;
    }

    @Override
    public void draw() {
        sketch.pushMatrix();
        sketch.translate(0, 0, BODY_Z);
        modelSet.draw();
        sketch.popMatrix();
    }
}
