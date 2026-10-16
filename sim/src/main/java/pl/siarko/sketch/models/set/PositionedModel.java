package pl.siarko.sketch.models.set;

import processing.core.PApplet;
import processing.core.PMatrix3D;
import processing.core.PVector;
import pl.siarko.sketch.Config;
import pl.siarko.sketch.models.DrawableModel;
import pl.siarko.sketch.models.modelLoader.STL;

public class PositionedModel extends DrawableModel{

    PMatrix3D transformations = new PMatrix3D();
    STL model;

    public PositionedModel(PApplet sketch, STL model){
        super(sketch);
        this.model = model;
    }

    public PMatrix3D getTransformations() {
        return transformations;
    }

    public void setTransformations(PMatrix3D transformations) {
        this.transformations = transformations;
    }

    public PositionedModel translate(PVector vector){
        this.transformations.translate(vector.x, vector.y, vector.z);
        return this;
    }
    public PositionedModel rotate(PVector vector){
        if(vector.x > 0 ){ this.transformations.rotateX(vector.x); }
        if(vector.y > 0 ){ this.transformations.rotateY(vector.y); }
        if(vector.z > 0 ){ this.transformations.rotateZ(vector.z); }
        return this;
    }
    public PositionedModel scale(float value){
        this.transformations.scale(value);
        return this;
    }
    public PositionedModel scale(PVector vector){
        this.transformations.scale(vector.x, vector.y, vector.z);
        return this;
    }

    @Override
    public void draw() {
        sketch.pushMatrix();
        sketch.applyMatrix(transformations);

        if(Config.MODEL_DEBUG){
            sketch.stroke(0, 255, 0);
            sketch.line(-10, 0, 10, 0);
            sketch.line(0, -10, 0, 10);
            sketch.line(0, 0, -10, 0, 0, 10);
        }

        sketch.translate(-model.getBB().x/2, -model.getBB().y/2, -model.getBB().z/2);
        sketch.shape(model.getShape());

        if(Config.MODEL_DEBUG){
            sketch.stroke(255, 0, 0);
            sketch.line(0, 0, 0, model.getBB().x,0, 0);
            sketch.line(0, 0, model.getBB().z, model.getBB().x,0, model.getBB().z);
            sketch.line(0, model.getBB().y, 0, model.getBB().x,model.getBB().y, 0);
            sketch.line(0, model.getBB().y, model.getBB().z, model.getBB().x,model.getBB().y, model.getBB().z);

            sketch.line(0, 0, 0, 0,model.getBB().y, 0);
            sketch.line(0, 0, model.getBB().z, 0,model.getBB().y, model.getBB().z);
            sketch.line(model.getBB().x, 0, 0, model.getBB().x, model.getBB().y, 0);
            sketch.line(model.getBB().x, 0, model.getBB().z, model.getBB().x,model.getBB().y, model.getBB().z);

            sketch.line(0, 0, 0, 0,0, model.getBB().z);
            sketch.line(model.getBB().x, 0, 0, model.getBB().x,0, model.getBB().z);
            sketch.line(0, model.getBB().y, 0, 0,model.getBB().y, model.getBB().z);
            sketch.line(model.getBB().x, model.getBB().y, 0, model.getBB().x, model.getBB().y, model.getBB().z);

        }

        sketch.popMatrix();
    }
}
