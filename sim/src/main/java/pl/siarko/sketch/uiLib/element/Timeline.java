package pl.siarko.sketch.uiLib.element;

import pl.siarko.sketch.util.AABBInt;
import processing.core.PApplet;
import processing.event.MouseEvent;

import java.awt.Color;
import java.util.ArrayList;
import java.util.List;
import java.util.function.LongConsumer;

/**
 * A time line: start..end, the position as a filled bar and a playhead, markers as coloured ticks (with a
 * short label above the bar when there is room). Click or drag to seek - the handler gets the time.
 */
public class Timeline extends Element {

    public static final class Marker {
        final long time;
        final Color color;
        final String label;

        public Marker(long time, Color color, String label) {
            this.time = time;
            this.color = color;
            this.label = label;
        }

        public long getTime() {
            return time;
        }
    }

    private long start = 0, end = 1, position = 0;
    private final List<Marker> markers = new ArrayList<>();
    private LongConsumer seekHandler = null;

    public Timeline setRange(long start, long end) {
        this.start = start;
        this.end = Math.max(start + 1, end);
        return this;
    }

    public Timeline setPosition(long position) {
        this.position = position;
        return this;
    }

    public Timeline setMarkers(List<Marker> markers) {
        this.markers.clear();
        this.markers.addAll(markers);
        return this;
    }

    public Timeline setSeekHandler(LongConsumer seekHandler) {
        this.seekHandler = seekHandler;
        return this;
    }

    private float xOf(long time, AABBInt area) {
        return area.getPX() + (float) (time - start) / (end - start) * area.getSX();
    }

    @Override
    protected void draw(PApplet sketch, AABBInt area) {
        sketch.push();
        sketch.noStroke();
        int barTop = area.getPY() + area.getSY() / 2;
        int barHeight = area.getSY() - area.getSY() / 2;
        sketch.fill(45, 45, 45);
        sketch.rect(area.getPX(), barTop, area.getSX(), barHeight);
        sketch.fill(21, 123, 147);
        sketch.rect(area.getPX(), barTop, xOf(position, area) - area.getPX(), barHeight);
        sketch.textSize(11);
        sketch.textAlign(PApplet.LEFT, PApplet.BOTTOM);
        float freeFrom = area.getPX();
        for (Marker m : markers) {
            float x = xOf(m.time, area);
            sketch.stroke(m.color.getRed(), m.color.getGreen(), m.color.getBlue());
            sketch.strokeWeight(2);
            sketch.line(x, barTop - 4, x, area.getPY() + area.getSY());
            if (m.label != null && x >= freeFrom) {
                sketch.noStroke();
                sketch.fill(m.color.getRed(), m.color.getGreen(), m.color.getBlue());
                sketch.text(m.label, x + 2, barTop - 2);
                freeFrom = x + sketch.textWidth(m.label) + 8;
            }
        }
        float head = xOf(position, area);
        sketch.stroke(255);
        sketch.strokeWeight(2);
        sketch.line(head, area.getPY(), head, area.getPY() + area.getSY());
        sketch.pop();
    }

    @Override
    protected void mouseEvent(MouseEvent event) {
        if ((event.getAction() == MouseEvent.CLICK || event.getAction() == MouseEvent.DRAG
                || event.getAction() == MouseEvent.PRESS) && seekHandler != null) {
            AABBInt area = getMouseEventBounds();
            float f = (float) (event.getX() - area.getPX()) / Math.max(1, area.getSX());
            f = Math.max(0, Math.min(1, f));
            seekHandler.accept(start + (long) (f * (end - start)));
        }
    }
}
