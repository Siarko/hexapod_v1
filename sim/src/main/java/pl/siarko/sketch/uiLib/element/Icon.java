package pl.siarko.sketch.uiLib.element;

import pl.siarko.sketch.uiLib.style.color.Text;
import pl.siarko.sketch.util.AABBInt;
import processing.core.PApplet;

import java.util.HashMap;
import java.util.Map;

/**
 * A small vector icon (docs/uilib.md U4): a shape drawn by name into the largest square centred in the element, in
 * the element's text colour (fill and stroke). The library has no shapes of its own - the app registers them
 * (`Icon.register`); an unknown name draws only the background.
 * XML: {@code <element type="Icon"><name>battery</name></element>}
 */
public class Icon extends Element {

    /** Draws an icon: the square's top left corner and side, px; fill and stroke are set to the icon's colour */
    @FunctionalInterface
    public interface Shape {
        void draw(PApplet sketch, float x, float y, float size);
    }

    private static final Map<String, Shape> SHAPES = new HashMap<>();

    /** Margin around the square, a share of its side */
    private static final float PADDING = 0.15f;

    protected String name = "";

    public static void register(String name, Shape shape) {
        SHAPES.put(name, shape);
    }

    public static boolean isRegistered(String name) {
        return SHAPES.containsKey(name);
    }

    public Icon() {
        this.getStyleContainer().set(new Text(), true);
    }

    public String getName() {
        return name;
    }

    public Icon setName(String name) {
        this.name = name == null ? "" : name;
        return this;
    }

    @Override
    protected void draw(PApplet sketch, AABBInt area) {
        sketch.rect(area.getPX(), area.getPY(), area.getSX(), area.getSY());
        Shape shape = SHAPES.get(name);
        if (shape == null) {
            return;
        }
        Text color = getCalculatedStyle(Text.class);
        float side = Math.min(area.getSX(), area.getSY());
        float size = side * (1 - 2 * PADDING);
        float x = area.getPX() + (area.getSX() - size) / 2;
        float y = area.getPY() + (area.getSY() - size) / 2;
        sketch.push();
        sketch.fill(color.getR(), color.getG(), color.getB(), color.getAlpha());
        sketch.stroke(color.getR(), color.getG(), color.getB(), color.getAlpha());
        sketch.strokeWeight(Math.max(1, size / 10));
        shape.draw(sketch, x, y, size);
        sketch.pop();
    }
}
