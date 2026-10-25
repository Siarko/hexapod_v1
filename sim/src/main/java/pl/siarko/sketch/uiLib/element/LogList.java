package pl.siarko.sketch.uiLib.element;

import pl.siarko.sketch.uiLib.style.TextAlign;
import pl.siarko.sketch.uiLib.style.TextSize;
import pl.siarko.sketch.uiLib.style.color.Text;
import pl.siarko.sketch.util.AABBInt;
import processing.core.PApplet;
import processing.event.MouseEvent;

import java.awt.Color;
import java.util.function.LongConsumer;

/**
 * A log (docs/uilib.md U12): lines of a time column and a coloured text in a ring buffer (`capacity`, the oldest
 * dropped), one line each - cut with "..." to the width, the whole text as the tooltip of the line under the mouse.
 * Scrolls with the wheel / the bar; at the bottom it follows new lines, scrolled up it stays. A line can carry a key
 * (e.g. its time in a recording): a click gives it to the click handler, `setHighlight` marks the last line whose key
 * is at most the given one (a playhead).
 * XML: {@code <element type="LogList"><capacity>1000</capacity></element>}
 */
public class LogList extends Element {

    public static final int BAR_WIDTH = 8;
    private static final Color TIME_COLOR = new Color(140, 140, 140);
    private static final Color HIGHLIGHT = new Color(21, 123, 147, 120);

    protected int capacity = 1000;

    private String[] times, texts;
    private Color[] colors;
    private long[] keys;
    private int head = 0, count = 0;
    /** Lines from the bottom the view is scrolled up (0 = following the newest) */
    private int scrolledUp = 0;
    private long highlight = Long.MIN_VALUE;
    private LongConsumer clickHandler = null;
    /** From the last draw: the line height, the lines that fit, where the lines start; the mouse's line */
    private float lineHeight = 15;
    private int visible = 1;
    private float firstY = 0;
    private int mouseLine = -1;
    private boolean dragging = false;

    public LogList() {
        this.getStyleContainer().set(new Text(), true);
    }

    private void ensure() {
        if (times == null || times.length != capacity) {
            times = new String[capacity];
            texts = new String[capacity];
            colors = new Color[capacity];
            keys = new long[capacity];
            head = count = 0;
        }
    }

    /** A line at the bottom. @param time the time column ("" none) @param color null = the text colour @param key for the click / the highlight */
    public LogList add(String time, String text, Color color, long key) {
        ensure();
        times[head] = time == null ? "" : time;
        texts[head] = text == null ? "" : text;
        colors[head] = color;
        keys[head] = key;
        head = (head + 1) % capacity;
        if (count < capacity) {
            count++;
        }
        if (scrolledUp > 0) {
            scrolledUp = Math.min(scrolledUp + 1, Math.max(0, count - visible));   // stays on what it shows
        }
        return this;
    }

    public LogList clear() {
        ensure();
        head = count = scrolledUp = 0;
        return this;
    }

    public int size() {
        return count;
    }

    /** The k-th line's text, oldest first */
    public String textAt(int k) {
        return texts[index(k)];
    }

    /** Marks the last line whose key is at most this (Long.MIN_VALUE: none) */
    public LogList setHighlight(long key) {
        this.highlight = key;
        return this;
    }

    public LogList setClickHandler(LongConsumer handler) {
        this.clickHandler = handler;
        return this;
    }

    /** Scroll so that the highlighted line shows (a recording's playhead jumped) */
    public LogList showHighlight() {
        int line = highlightedLine();
        if (line >= 0) {
            int bottom = count - 1 - scrolledUp, top = bottom - visible + 1;
            if (line < top || line > bottom) {
                scrolledUp = Math.max(0, Math.min(count - visible, count - 1 - line - visible / 2));
            }
        }
        return this;
    }

    private int index(int k) {
        return (head - count + k + capacity * 2) % capacity;
    }

    int highlightedLine() {
        if (highlight == Long.MIN_VALUE) {
            return -1;
        }
        int found = -1;
        for (int k = 0; k < count; k++) {
            if (keys[index(k)] <= highlight) {
                found = k;
            }
        }
        return found;
    }

    @Override
    protected void draw(PApplet sketch, AABBInt area) {
        ensure();
        sketch.rect(area.getPX(), area.getPY(), area.getSX(), area.getSY());
        Text text = getCalculatedStyle(Text.class);
        TextSize size = getCalculatedStyle(TextSize.class);
        sketch.push();
        size.applyWrapper(sketch, this);
        lineHeight = sketch.textAscent() + sketch.textDescent();
        visible = Math.max(1, (int) ((area.getSY() - 4) / lineHeight));
        scrolledUp = Math.max(0, Math.min(scrolledUp, count - visible));
        int first = Math.max(0, count - visible - scrolledUp);
        int last = Math.min(count, first + visible);
        boolean bar = count > visible;
        float x0 = area.getPX() + 4, x1 = area.getPX() + area.getSX() - 4 - (bar ? BAR_WIDTH : 0);
        float timeWidth = 0;
        for (int k = first; k < last; k++) {
            timeWidth = Math.max(timeWidth, sketch.textWidth(times[index(k)]));
        }
        float textX = x0 + (timeWidth > 0 ? timeWidth + 8 : 0);
        int highlighted = highlightedLine();
        firstY = area.getPY() + 2;
        sketch.noStroke();
        sketch.textAlign(PApplet.LEFT, PApplet.TOP);
        for (int k = first; k < last; k++) {
            int i = index(k);
            float y = firstY + (k - first) * lineHeight;
            if (k == highlighted) {
                sketch.fill(HIGHLIGHT.getRed(), HIGHLIGHT.getGreen(), HIGHLIGHT.getBlue(), HIGHLIGHT.getAlpha());
                sketch.rect(area.getPX(), y, area.getSX() - (bar ? BAR_WIDTH : 0), lineHeight);
            }
            sketch.fill(TIME_COLOR.getRed(), TIME_COLOR.getGreen(), TIME_COLOR.getBlue());
            sketch.text(times[i], x0, y);
            Color c = colors[i] != null ? colors[i] : text.get();
            sketch.fill(c.getRed(), c.getGreen(), c.getBlue(), c.getAlpha());
            String line = TextAlign.layoutLines(texts[i].replace('\n', ' '), (int) (x1 - textX), 1,
                    s -> (int) Math.ceil(sketch.textWidth(s))).getFirst();
            sketch.text(line, textX, y);
        }
        if (bar) {
            float bx = area.getPX() + area.getSX() - BAR_WIDTH;
            sketch.fill(35, 35, 35);
            sketch.rect(bx, area.getPY(), BAR_WIDTH, area.getSY());
            float thumb = Math.max(14, (float) area.getSY() * visible / count);
            float y = area.getPY() + (area.getSY() - thumb) * first / Math.max(1, count - visible);
            sketch.fill(dragging ? 170 : 120);
            sketch.rect(bx + 1, y, BAR_WIDTH - 2, thumb, 3);
        }
        sketch.pop();
    }

    /** The line under the mouse's whole text */
    @Override
    public String getTooltipText() {
        String own = super.getTooltipText();
        if (!isDisabled() && mouseLine >= 0 && mouseLine < count) {
            int i = index(mouseLine);
            return times[i].isEmpty() ? texts[i] : times[i] + "  " + texts[i];
        }
        return own;
    }

    @Override
    protected void mouseEvent(MouseEvent event) {
        AABBInt area = getMouseEventBounds();
        if (area == null) {
            return;
        }
        int first = Math.max(0, count - visible - scrolledUp);
        int line = first + (int) ((event.getY() - firstY) / lineHeight);
        mouseLine = event.getAction() == MouseEvent.EXIT || line >= count ? -1 : line;
        boolean onBar = event.getX() >= area.getPX() + area.getSX() - BAR_WIDTH && count > visible;
        switch (event.getAction()) {
            case MouseEvent.WHEEL -> scrolledUp = Math.max(0, Math.min(count - visible, scrolledUp - event.getCount() * 3));
            case MouseEvent.PRESS -> dragging = onBar;
            case MouseEvent.RELEASE -> dragging = false;
            case MouseEvent.CLICK -> {
                if (!onBar && mouseLine >= 0 && clickHandler != null) {
                    clickHandler.accept(keys[index(mouseLine)]);
                }
            }
            default -> { }
        }
        if (dragging && (event.getAction() == MouseEvent.PRESS || event.getAction() == MouseEvent.DRAG)) {
            float share = (float) (event.getY() - area.getPY()) / Math.max(1, area.getSY());
            int topLine = Math.round(share * count - visible / 2f);
            scrolledUp = Math.max(0, Math.min(count - visible, count - visible - topLine));
        }
    }
}
