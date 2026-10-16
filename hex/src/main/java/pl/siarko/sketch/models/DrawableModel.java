package pl.siarko.sketch.models;

import processing.core.PApplet;

public abstract class DrawableModel {

    protected Segment segment;
    protected final PApplet sketch;

    public DrawableModel(PApplet sketch){
        this.sketch = sketch;
    }

    public DrawableModel setSegment(Segment segment){
        this.segment = segment;
        return this;
    }


    public abstract void draw();
}
