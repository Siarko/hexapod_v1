package pl.siarko.sketch.models.set;

import processing.core.PApplet;
import processing.core.PMatrix3D;
import processing.core.PVector;
import pl.siarko.sketch.models.DrawableModel;

import java.util.ArrayDeque;

public class ModelSet extends DrawableModel {

    private ArrayDeque<PositionedModel> models = new ArrayDeque<>();

    public ModelSet(PApplet sketch) {
        super(sketch);
    }

    public ModelSet addModel(PositionedModel model){
        this.models.add(model);
        return this;
    }

    public ModelSet scale(float scale){
        for(PositionedModel model: models){
            model.scale(scale);
            this.scaleTranslations(model, new PVector(scale, scale, scale));
        }
        return this;
    }

    public ModelSet scale(PVector scale){
        for(PositionedModel model: models){
            model.scale(scale);
            this.scaleTranslations(model, scale);
        }
        return this;
    }

    @Override
    public void draw() {
        for(PositionedModel model: models){
            model.draw();
        }
    }

    private void scaleTranslations(PositionedModel model, PVector scale){
        PMatrix3D trans = model.getTransformations();
        PVector position = new PVector(
                trans.multX(0,0,0),
                trans.multY(0,0,0),
                trans.multZ(0,0,0)
        );
        model.translate(new PVector(position.x*scale.x,position.y*scale.y,position.z*scale.z));
    }
}
