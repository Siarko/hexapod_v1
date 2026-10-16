package pl.siarko.sketch.uiLib.style.color;

import pl.siarko.sketch.uiLib.element.Element;
import processing.core.PApplet;

import java.awt.*;

public class Stroke extends AbstractColor {

    public Stroke() {
    }

    public Stroke(Color color) {
        super(color);
    }

    public Stroke(int r, int g, int b) {
        super(r, g, b);
    }

    public Stroke(int r, int g, int b, int a) {
        super(r, g, b, a);
    }

    @Override
    public void apply(PApplet sketch, Element element) {
        sketch.stroke(this.getR(), this.getG(), this.getB());
    }
}
