package pl.siarko.sketch.uiLib.element;

import org.junit.jupiter.api.Test;

import java.awt.Color;

import static org.junit.jupiter.api.Assertions.assertEquals;

/** Chart's ring buffer and vertical range (the drawing itself: screenshots) */
class ChartTest {

    @Test
    void ringBufferKeepsTheNewest() {
        Chart chart = new Chart();
        chart.capacity = 4;
        int s = chart.addSeries(Color.WHITE);
        for (int k = 0; k < 6; k++) {
            chart.add(s, k * 100L, k);
        }
        assertEquals(4, chart.pointCount(s));
        assertEquals(2, chart.valueAt(s, 0));
        assertEquals(5, chart.valueAt(s, 3));
        chart.clear();
        assertEquals(0, chart.pointCount(s));
    }

    @Test
    void autoRangeFromTheVisiblePointsOnly() {
        Chart chart = new Chart();
        int s = chart.addSeries(Color.WHITE);
        chart.add(s, 0, 100);       // outside the window
        chart.add(s, 5000, 7.5f);
        chart.add(s, 6000, 8.2f);
        chart.computeRange(1000, 11000);
        // 7.5 .. 8.2 is narrower than minSpan (1): widened around its middle
        assertEquals(7.35f, chart.rangeLo, 1e-5);
        assertEquals(8.35f, chart.rangeHi, 1e-5);
    }

    @Test
    void fixedLowEndAndMinimumSpan() {
        Chart chart = new Chart();
        chart.min = 0;
        int s = chart.addSeries(Color.WHITE);
        chart.add(s, 0, 0.2f);
        chart.computeRange(-10000, 0);
        assertEquals(0, chart.rangeLo);
        assertEquals(1, chart.rangeHi);   // at least minSpan above the fixed end
        chart.add(s, 0, 30);
        chart.computeRange(-10000, 0);
        assertEquals(30, chart.rangeHi);
        chart.setRange(0, 20);
        chart.computeRange(-10000, 0);
        assertEquals(20, chart.rangeHi);  // fixed: the point is clipped when drawn
    }
}
