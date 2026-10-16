package pl.siarko.sketch.uiLib.style.color;

import pl.siarko.sketch.uiLib.element.Element;
import processing.core.PApplet;

import java.awt.*;

public class Background extends AbstractColor {

    public Background() {
    }

    public Background(Color color) {
        super(color);
    }

    public Background(int r, int g, int b) {
        super(r, g, b);
    }

    public Background(int r, int g, int b, int a) {
        super(r, g, b, a);
    }

    @Override
    public void apply(PApplet sketch, Element element) {
        sketch.fill(getR(), getG(), getB(), getAlpha());
    }

}
