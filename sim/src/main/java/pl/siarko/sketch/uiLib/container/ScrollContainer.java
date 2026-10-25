package pl.siarko.sketch.uiLib.container;

import pl.siarko.sketch.util.AABBInt;
import processing.core.PApplet;
import processing.event.MouseEvent;

/**
 * A vertical FlatContainer that scrolls (docs/uilib.md U5): its children keep their own sizes (contentSize); taller
 * than the area, the content is clipped to it and a scroll bar appears at the right. The mouse wheel scrolls it - not
 * the slider under the mouse (Ctrl + wheel reaches the children); the bar can be dragged.
 * XML: {@code <container type="ScrollContainer"><children>...</children></container>} (a child sized "the rest" gets
 * what is left when everything fits, else nothing).
 */
public class ScrollContainer extends FlatContainer {

    public static final int BAR_WIDTH = 8;
    /** One wheel notch, px */
    public static final int WHEEL_STEP = 40;

    private int scroll = 0, maxScroll = 0, content = 0;
    private AABBInt viewport = null;
    private boolean dragging = false;

    public ScrollContainer() {
        setDirection(VERTICAL);
    }

    public int getScroll() {
        return scroll;
    }

    public int getMaxScroll() {
        return maxScroll;
    }

    /** Scroll to y px from the top (clamped) */
    public ScrollContainer setScroll(int y) {
        scroll = Math.max(0, Math.min(maxScroll, y));
        return this;
    }

    @Override
    public void draw(PApplet sketch, AABBInt area) {
        viewport = area;
        content = contentSize(area.getSY());
        maxScroll = Math.max(0, content - area.getSY());
        scroll = Math.max(0, Math.min(maxScroll, scroll));
        int bar = maxScroll > 0 ? BAR_WIDTH : 0;
        AABBInt inner = new AABBInt(area.getPX(), area.getPY() - scroll, area.getSX() - bar, Math.max(content, area.getSY()));
        sketch.clip(area.getPX(), area.getPY(), area.getSX(), area.getSY());
        super.draw(sketch, inner);
        sketch.noClip();
        if (bar > 0) {
            float x = area.getPX() + area.getSX() - bar;
            sketch.noStroke();
            sketch.fill(35, 35, 35);
            sketch.rect(x, area.getPY(), bar, area.getSY());
            float thumb = Math.max(20, (float) area.getSY() * area.getSY() / content);
            float y = area.getPY() + (area.getSY() - thumb) * scroll / maxScroll;
            sketch.fill(dragging ? 170 : 120);
            sketch.rect(x + 1, y, bar - 2, thumb, 3);
        }
    }

    @Override
    public boolean handleMouseUpdate(MouseEvent event) {
        if (viewport != null && maxScroll > 0) {
            if (event.getAction() == MouseEvent.WHEEL && !event.isControlDown()) {
                setScroll(scroll + event.getCount() * WHEEL_STEP);
                return true;
            }
            boolean onBar = event.getX() >= viewport.getPX() + viewport.getSX() - BAR_WIDTH;
            if (event.getAction() == MouseEvent.PRESS && onBar) {
                dragging = true;
            }
            if (event.getAction() == MouseEvent.RELEASE) {
                dragging = false;
            }
            if (dragging && (event.getAction() == MouseEvent.PRESS || event.getAction() == MouseEvent.DRAG)) {
                float share = (float) (event.getY() - viewport.getPY()) / Math.max(1, viewport.getSY());
                setScroll(Math.round(share * content - viewport.getSY() / 2f));
                return true;
            }
        }
        return super.handleMouseUpdate(event);
    }
}
