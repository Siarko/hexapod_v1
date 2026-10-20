package pl.siarko.sketch.models;

import processing.core.PApplet;
import processing.core.PConstants;
import processing.core.PVector;
import pl.siarko.sketch.models.set.ModelSet;

public class LegPartModel extends DrawableModel {

    private PVector size = new PVector();
    private PVector origin = new PVector();
    private Cylinder joint;
    private ModelSet modelSet;

    public LegPartModel(PApplet sketch){
        super(sketch);
        this.joint = new Cylinder(sketch);
        this.modelSet = new ModelSet(sketch);
    }

    public LegPartModel setSize(PVector size) {
        this.size = size;
        this.joint.setRadius(10);
        this.joint.setHeight(10);
        return this;
    }

    public LegPartModel setOrigin(PVector origin) {
        this.origin = origin;
        return this;
    }

    public LegPartModel setModelSet(ModelSet set){
        this.modelSet = set;
        return this;
    }


    public void draw(){
        //rotations
        if(this.segment != null){
            sketch.pushMatrix();
            sketch.pushMatrix();
            if(this.segment.getRotationAxis().z == 1){ sketch.rotateX(PApplet.radians(90));}
            if(this.segment.getRotationAxis().x == 1){ sketch.rotateZ(PApplet.radians(90));}
            //this.joint.draw();
            float load = this.segment.getLoad();
            if(load < 0){
                this.sketch.stroke(255, 10, 10);
                this.sketch.strokeWeight(3);
            }else{
                // static load: green (none) -> yellow (35 % of the stall torque) -> red (70 % and more), thicker
                float t = Math.min(load / 0.7f, 1);
                this.sketch.stroke(t < 0.5f ? 510 * t : 255, t < 0.5f ? 220 : 220 * (2 - 2 * t), 20);
                this.sketch.strokeWeight(5 + 7 * t);
            }
            float half = load < 0 ? 20 : 32;   // sticks out of the model when it shows the load
            this.sketch.line(0, -half, 0, half);
            this.sketch.strokeWeight(1);
            sketch.popMatrix();


            this.sketch.fill(0,125,30, 180);
            this.sketch.stroke(10, 150, 30);
            if(this.segment.getRotationAxis().y == 1){ sketch.rotateX(PApplet.radians(90));}
            if(this.segment.getRotationAxis().x == 1){ sketch.rotateY(PApplet.radians(90));}
            float rotation = segment.getRotation();
            if(this.segment.getRotationAxis().z == 1){
                rotation = -segment.getRotation();
            }
            sketch.rotateZ(rotation);
            this.sketch.fill(0,50, 200, 100);
            this.sketch.arc(0,0,50, 50, segment.getMaxTopRotation(), segment.getMaxBottomRotation(), PConstants.PIE);
            sketch.popMatrix();
        }

        //model
        sketch.pushMatrix();
        this.modelSet.draw();
        sketch.popMatrix();

    }
}
