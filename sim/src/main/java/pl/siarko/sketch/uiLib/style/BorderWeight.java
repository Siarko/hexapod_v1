package pl.siarko.sketch.uiLib.style;

import pl.siarko.sketch.uiLib.element.Element;
import processing.core.PApplet;

public class BorderWeight extends GfxStyle {

    private int weight;

    public BorderWeight(){
        weight = 0;
    }

    public BorderWeight(int weight){
        this.weight = weight;
    }

    @Override
    public void apply(PApplet sketch, Element element) {
        sketch.strokeWeight(this.weight);
    }

    public int getWeight() {
        return weight;
    }

    public BorderWeight setWeight(int weight) {
        this.weight = weight;
        return this;
    }

    @Override
    public String toString() {
        return "BorderWeight{" + weight + '}';
    }
}
