package pl.siarko.sketch.uiLib.view;

import pl.siarko.sketch.uiLib.container.Container;
import pl.siarko.sketch.uiLib.element.Element;
import pl.siarko.sketch.uiLib.style.TextAlign;
import pl.siarko.sketch.util.AABBInt;
import processing.core.PApplet;

import java.util.ArrayDeque;

/**
 * Tooltips (docs/uilib.md U9): the deepest element under the mouse with a tooltip text (Element.getTooltipText - a
 * disabled one says why) gets it drawn next to the mouse, over everything, after the mouse rested on it DELAY_MS;
 * kept inside the window, wrapped at MAX_WIDTH.
 */
public class TooltipRenderer {

    public static final int DELAY_MS = 400;
    public static final int MAX_WIDTH = 280;
    private static final int PADDING = 5;
    private static final int TEXT_SIZE = 13;

    private Element target = null;
    private long since = 0;

    public void draw(PApplet sketch, Iterable<View> views) {
        Element found = null;
        for (View v : views) {
            if (v.isActive() && v.getContainer() != null) {
                Element e = deepest(v.getContainer(), sketch.mouseX, sketch.mouseY);
                if (e != null) {
                    found = e;
                }
            }
        }
        long now = sketch.millis();
        if (found != target) {
            target = found;
            since = now;
        }
        String text = found != null ? found.getTooltipText() : null;
        if (text == null || text.isEmpty() || now - since < DELAY_MS) {
            return;
        }
        sketch.push();
        sketch.textSize(TEXT_SIZE);
        ArrayDeque<String> lines = TextAlign.layoutLines(text, MAX_WIDTH, 30, s -> (int) Math.ceil(sketch.textWidth(s)));
        float lineHeight = sketch.textAscent() + sketch.textDescent();
        float w = 0;
        for (String line : lines) {
            w = Math.max(w, sketch.textWidth(line));
        }
        w += 2 * PADDING;
        float h = lines.size() * lineHeight + 2 * PADDING;
        float x = Math.min(sketch.mouseX + 12, sketch.width - w - 2);
        float y = sketch.mouseY + 18;
        if (y + h > sketch.height - 2) {
            y = Math.max(2, sketch.mouseY - h - 6);
        }
        x = Math.max(2, x);
        sketch.stroke(110);
        sketch.strokeWeight(1);
        sketch.fill(30, 30, 30, 240);
        sketch.rect(x, y, w, h);
        sketch.fill(235);
        sketch.textAlign(PApplet.LEFT, PApplet.TOP);
        float ty = y + PADDING;
        for (String line : lines) {
            sketch.text(line, x + PADDING, ty);
            ty += lineHeight;
        }
        sketch.pop();
    }

    /** The deepest element at (x, y) with a tooltip text, null if none (inside a container: only within its bounds) */
    static Element deepest(Element e, int x, int y) {
        AABBInt b = e.getMouseEventBounds();
        if (!e.isActive() || b == null || !b.isPixelInBound(x, y)) {
            return null;
        }
        if (e instanceof Container c) {
            for (Element child : c.getChildren()) {
                Element found = deepest(child, x, y);
                if (found != null) {
                    return found;
                }
            }
        }
        String text = e.getTooltipText();
        return text != null && !text.isEmpty() ? e : null;
    }
}
