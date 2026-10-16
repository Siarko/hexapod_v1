package pl.siarko.sketch.uiLib.style;

import pl.siarko.sketch.uiLib.element.Element;
import processing.core.PApplet;

public class TextSize extends GfxStyle {

    int size = 15;

    public TextSize(){}
    public TextSize(int size){
        this.setSize(size);
    }

    public int getSize() {
        return size;
    }

    public TextSize setSize(int size) {
        this.size = size;
        return this;
    }

    @Override
    public void apply(PApplet sketch, Element element) {
        sketch.textSize(this.getSize());
    }

    public void set(int size){
        this.setSize(size);
    }

    @Override
    public String toString() {
        return super.toString()+"{" + size +
                '}';
    }
}
