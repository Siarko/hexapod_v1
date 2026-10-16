package pl.siarko.sketch.uiLib.style.color;

import pl.siarko.sketch.uiLib.element.Element;
import processing.core.PApplet;

import java.awt.*;

public class Text extends AbstractColor {

    public Text() {
        super(new Color(255,255,255));
    }

    public Text(Color color) {
        super(color);
    }

    public Text(int r, int g, int b) {
        super(r, g, b);
    }

    public Text(int r, int g, int b, int a) {
        super(r, g, b, a);
    }

    @Override
    public void apply(PApplet sketch, Element element) {
        sketch.fill(getR(), getG(), getB(), getAlpha());
    }

    @Override
    public boolean autoApply() {
        return false;
    }
}
