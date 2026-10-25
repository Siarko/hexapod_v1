package pl.siarko.sketch.uiLib.element;

import pl.siarko.sketch.uiLib.style.TextSize;
import pl.siarko.sketch.uiLib.style.color.Text;
import pl.siarko.sketch.util.AABBInt;
import processing.core.PApplet;

import java.awt.Color;
import java.util.ArrayList;
import java.util.List;

/**
 * A time series chart (docs/uilib.md): a title and the current value's text in a header line, below it the last
 * `window` ms of each series as a line, optional reference lines (a limit) and the range's ends. Points go into a ring
 * buffer per series (no allocation per point or frame); a gap longer than `gap` ms breaks the line (no data then).
 * The right edge is the newest point, or `setNow` (a replay: the playhead).
 * XML: {@code <element type="Chart"><title>tick ms</title><window>10000</window><min>0</min></element>} - min / max
 * left out (NaN): from the visible points, at least `minSpan` apart.
 */
public class Chart extends Element {

    private static final class Series {
        final Color color;
        final long[] time;
        final float[] value;
        int head = 0, count = 0;

        Series(Color color, int capacity) {
            this.color = color;
            this.time = new long[capacity];
            this.value = new float[capacity];
        }

        void add(long t, float v) {
            time[head] = t;
            value[head] = v;
            head = (head + 1) % time.length;
            count = Math.min(count + 1, time.length);
        }

        /** The k-th point, oldest first */
        int index(int k) {
            return (head - count + k + time.length) % time.length;
        }
    }

    private record Line(float value, Color color) {
    }

    protected String title = "";
    protected long window = 10000;
    protected long gap = 1000;
    protected int capacity = 1024;
    protected float min = Float.NaN, max = Float.NaN;
    protected float minSpan = 1;

    private final List<Series> series = new ArrayList<>();
    private final List<Line> lines = new ArrayList<>();
    private String valueText = "";
    private Color valueColor = null;
    private long now = Long.MIN_VALUE;

    public Chart() {
        this.getStyleContainer().set(new Text(), true);
    }

    /** A new series drawn in this colour: its index for add() */
    public int addSeries(Color color) {
        series.add(new Series(color, capacity));
        return series.size() - 1;
    }

    public Chart add(int seriesIndex, long timeMs, float value) {
        series.get(seriesIndex).add(timeMs, value);
        return this;
    }

    /** All points gone (the series stay) */
    public Chart clear() {
        for (Series s : series) {
            s.head = s.count = 0;
        }
        return this;
    }

    /** A horizontal line at this value (a limit), drawn when inside the range */
    public Chart addLine(float value, Color color) {
        lines.add(new Line(value, color));
        return this;
    }

    /** The reference lines gone */
    public Chart clearLines() {
        lines.clear();
        return this;
    }

    /** The header's right side, e.g. the newest value with its unit; colour null = the text colour */
    public Chart setValueText(String text, Color color) {
        this.valueText = text == null ? "" : text;
        this.valueColor = color;
        return this;
    }

    /** The right edge's time, ms (Long.MIN_VALUE: the newest point) */
    public Chart setNow(long now) {
        this.now = now;
        return this;
    }

    public Chart setTitle(String title) {
        this.title = title == null ? "" : title;
        return this;
    }

    public Chart setWindow(long windowMs) {
        this.window = Math.max(1, windowMs);
        return this;
    }

    public Chart setRange(float min, float max) {
        this.min = min;
        this.max = max;
        return this;
    }

    @Override
    protected void draw(PApplet sketch, AABBInt area) {
        sketch.rect(area.getPX(), area.getPY(), area.getSX(), area.getSY());
        Text text = getCalculatedStyle(Text.class);
        TextSize size = getCalculatedStyle(TextSize.class);
        sketch.push();
        size.applyWrapper(sketch, this);
        float lineHeight = sketch.textAscent() + sketch.textDescent();
        float x0 = area.getPX() + 2, x1 = area.getPX() + area.getSX() - 2;
        float top = area.getPY() + lineHeight + 2, bottom = area.getPY() + area.getSY() - 2;
        // header: the title left, the value right
        sketch.noStroke();
        sketch.textAlign(PApplet.LEFT, PApplet.TOP);
        sketch.fill(text.getR(), text.getG(), text.getB(), text.getAlpha());
        sketch.text(title, x0, area.getPY());
        if (!valueText.isEmpty()) {
            Color c = valueColor != null ? valueColor : text.get();
            sketch.fill(c.getRed(), c.getGreen(), c.getBlue(), c.getAlpha());
            sketch.textAlign(PApplet.RIGHT, PApplet.TOP);
            sketch.text(valueText, x1, area.getPY());
        }
        long right = now != Long.MIN_VALUE ? now : newest();
        if (right == Long.MIN_VALUE || bottom - top < 4) {
            sketch.pop();
            return;
        }
        long left = right - window;
        computeRange(left, right);
        float lo = rangeLo, hi = rangeHi;
        // the range's ends, small, at the left
        sketch.textSize(Math.max(8, size.getSize() * 0.7f));
        sketch.fill(text.getR(), text.getG(), text.getB(), 140);
        sketch.textAlign(PApplet.LEFT, PApplet.TOP);
        sketch.text(format(hi), x0, top);
        sketch.textAlign(PApplet.LEFT, PApplet.BOTTOM);
        sketch.text(format(lo), x0, bottom);
        sketch.noFill();
        sketch.strokeWeight(1);
        for (Line l : lines) {
            if (l.value >= lo && l.value <= hi) {
                float y = yOf(l.value, lo, hi, top, bottom);
                sketch.stroke(l.color.getRed(), l.color.getGreen(), l.color.getBlue(), l.color.getAlpha());
                sketch.line(x0, y, x1, y);
            }
        }
        sketch.strokeWeight(1.5f);
        for (Series s : series) {
            sketch.stroke(s.color.getRed(), s.color.getGreen(), s.color.getBlue(), s.color.getAlpha());
            float px = 0, py = 0;
            long pt = Long.MIN_VALUE;
            for (int k = 0; k < s.count; k++) {
                int i = s.index(k);
                long t = s.time[i];
                if (t < left || t > right || Float.isNaN(s.value[i])) {
                    pt = Long.MIN_VALUE;
                    continue;
                }
                float x = x0 + (float) (t - left) / window * (x1 - x0);
                float y = yOf(Math.max(lo, Math.min(hi, s.value[i])), lo, hi, top, bottom);
                if (pt != Long.MIN_VALUE && t - pt <= gap) {
                    sketch.line(px, py, x, y);
                }
                px = x;
                py = y;
                pt = t;
            }
        }
        sketch.pop();
    }

    /** The range's ends of computeRange */
    float rangeLo, rangeHi;

    /** The vertical range for the points in left..right: the fixed ends, or the points' (at least minSpan apart) */
    void computeRange(long left, long right) {
        float lo = min, hi = max;
        if (Float.isNaN(lo) || Float.isNaN(hi)) {
            float seenLo = Float.POSITIVE_INFINITY, seenHi = Float.NEGATIVE_INFINITY;
            for (Series s : series) {
                for (int k = 0; k < s.count; k++) {
                    int i = s.index(k);
                    if (s.time[i] >= left && s.time[i] <= right && !Float.isNaN(s.value[i])) {
                        seenLo = Math.min(seenLo, s.value[i]);
                        seenHi = Math.max(seenHi, s.value[i]);
                    }
                }
            }
            if (seenLo > seenHi) {   // no points: around the fixed end, or 0
                seenLo = seenHi = !Float.isNaN(lo) ? lo : !Float.isNaN(hi) ? hi : 0;
            }
            if (Float.isNaN(lo)) {
                lo = seenLo;
            }
            if (Float.isNaN(hi)) {
                hi = seenHi;
            }
            if (hi - lo < minSpan) {
                boolean fixedLo = !Float.isNaN(min), fixedHi = !Float.isNaN(max);
                float mid = (hi + lo) / 2;
                lo = fixedLo ? lo : fixedHi ? hi - minSpan : mid - minSpan / 2;
                hi = fixedHi ? hi : lo + minSpan;
            }
        }
        rangeLo = lo;
        rangeHi = hi;
    }

    /** The k-th visible point of a series, oldest first (tests) */
    float valueAt(int seriesIndex, int k) {
        Series s = series.get(seriesIndex);
        return s.value[s.index(k)];
    }

    int pointCount(int seriesIndex) {
        return series.get(seriesIndex).count;
    }

    private long newest() {
        long t = Long.MIN_VALUE;
        for (Series s : series) {
            if (s.count > 0) {
                t = Math.max(t, s.time[s.index(s.count - 1)]);
            }
        }
        return t;
    }

    private static float yOf(float v, float lo, float hi, float top, float bottom) {
        return hi > lo ? bottom - (v - lo) / (hi - lo) * (bottom - top) : (top + bottom) / 2;
    }

    private static String format(float v) {
        return Math.abs(v) >= 100 || v == Math.round(v) ? String.valueOf(Math.round(v)) : String.format(java.util.Locale.ROOT, "%.1f", v);
    }
}
