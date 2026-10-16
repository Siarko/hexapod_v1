package pl.siarko.sketch.uiLib.style;

import pl.siarko.sketch.uiLib.element.Element;
import processing.core.PApplet;

public class LineWeight extends GfxStyle {

    private int weight = 1;

    @Override
    public void apply(PApplet sketch, Element element) {
        sketch.strokeWeight(this.weight);
    }

    public int getWeight() {
        return weight;
    }

    public LineWeight setWeight(int weight) {
        this.weight = weight;
        return this;
    }

    @Override
    public String toString() {
        return "LineWeight{" + weight + '}';
    }
}
