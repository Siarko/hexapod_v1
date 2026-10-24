package pl.siarko.sketch.models;

import processing.core.PApplet;
import processing.core.PVector;
import pl.siarko.sketch.models.modelLoader.ModelLoader;
import pl.siarko.sketch.models.set.ModelSet;
import pl.siarko.sketch.models.set.PositionedModel;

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

    public void loadModels(){
        modelSet.addModel(
                new PositionedModel(sketch, ModelLoader.loadSTL(sketch, "body_center"))
                        .translate(new PVector(0, 9, 21.5f))
                        .rotate(new PVector(0,0,PApplet.radians(90)))
        ).addModel(
                new PositionedModel(sketch, ModelLoader.loadSTL(sketch, "body_bottom"))
                        .translate(new PVector(0, 0, 0))
        ).addModel(
                new PositionedModel(sketch, ModelLoader.loadSTL(sketch, "body_top"))
                        .translate(new PVector(0, -.5f, 29.5f))
                        .rotate(new PVector(0, 0, PApplet.radians(180)))
        ).addModel(
                new PositionedModel(sketch, ModelLoader.loadSTL(sketch, "body_side_wall"))
                        .translate(new PVector(-20,0,13))
                        .rotate(new PVector(PApplet.radians(90), PApplet.radians(90), 0))
        ).addModel(
                new PositionedModel(sketch, ModelLoader.loadSTL(sketch, "body_side_wall"))
                        .translate(new PVector(20,0,13))
                        .rotate(new PVector(PApplet.radians(90), PApplet.radians(270), 0))
        ).addModel(
                new PositionedModel(sketch, ModelLoader.loadSTL(sketch, "body_back_wall"))
                        .translate(new PVector(0,55,13))
                        .rotate(new PVector(PApplet.radians(90), 0, 0))
        ).addModel(
                new PositionedModel(sketch, ModelLoader.loadSTL(sketch, "thigh_top"))
                        .translate(new PVector(-43.5f, -0.5f, 27.5f))
        ).addModel(
                new PositionedModel(sketch, ModelLoader.loadSTL(sketch, "thigh_top"))
                        .translate(new PVector(43.5f, -0.5f, 27.5f))
                        .rotate(new PVector(0,0,PApplet.radians(180)))
        ).addModel(
                new PositionedModel(sketch, ModelLoader.loadSTL(sketch, "thigh_bottom"))
                        .translate(new PVector(43.8f, 0, 7))
        ).addModel(
                new PositionedModel(sketch, ModelLoader.loadSTL(sketch, "thigh_bottom"))
                        .translate(new PVector(-43.8f, 0, 7))
                        .rotate(new PVector(0,0,PApplet.radians(180)))
        ).addModel(
                new PositionedModel(sketch, ModelLoader.loadSTL(sketch, "thigh_top"))
                        .translate(new PVector(-32f, -65.5f, 27.5f))
                        .rotate(new PVector(0,0,PApplet.radians(45)))
        ).addModel(
                new PositionedModel(sketch, ModelLoader.loadSTL(sketch, "thigh_top"))
                        .translate(new PVector(32f, -65.5f, 27.5f))
                        .rotate(new PVector(0,0,PApplet.radians(45+90)))
        ).addModel(
                new PositionedModel(sketch, ModelLoader.loadSTL(sketch, "thigh_top"))
                        .translate(new PVector(32f, 65f, 27.5f))
                        .rotate(new PVector(0,0,PApplet.radians(45+180)))
        ).addModel(
                new PositionedModel(sketch, ModelLoader.loadSTL(sketch, "thigh_top"))
                        .translate(new PVector(-32f, 65f, 27.5f))
                        .rotate(new PVector(0,0,PApplet.radians(45+270)))
        ).addModel(
                new PositionedModel(sketch, ModelLoader.loadSTL(sketch, "thigh_bottom"))
                        .translate(new PVector(-32f, -65.5f, 7))
                        .rotate(new PVector(0,0,PApplet.radians(45+180)))
        ).addModel(
                new PositionedModel(sketch, ModelLoader.loadSTL(sketch, "thigh_bottom"))
                        .translate(new PVector(32f, -65.5f, 7))
                        .rotate(new PVector(0,0,PApplet.radians(45+270)))
        ).addModel(
                new PositionedModel(sketch, ModelLoader.loadSTL(sketch, "thigh_bottom"))
                        .translate(new PVector(32f, 65f, 7))
                        .rotate(new PVector(0,0,PApplet.radians(45)))
        ).addModel(
                new PositionedModel(sketch, ModelLoader.loadSTL(sketch, "thigh_bottom"))
                        .translate(new PVector(-32f, 65f, 7))
                        .rotate(new PVector(0,0,PApplet.radians(45+90)))
        );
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
