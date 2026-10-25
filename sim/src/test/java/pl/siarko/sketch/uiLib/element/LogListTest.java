package pl.siarko.sketch.uiLib.element;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;

/** LogList's ring buffer and the highlighted line (the drawing: screenshots) */
class LogListTest {

    @Test
    void keepsTheNewestLines() {
        LogList log = new LogList();
        log.capacity = 3;
        for (int k = 0; k < 5; k++) {
            log.add("", "line " + k, null, k);
        }
        assertEquals(3, log.size());
        assertEquals("line 2", log.textAt(0));
        assertEquals("line 4", log.textAt(2));
        log.clear();
        assertEquals(0, log.size());
    }

    @Test
    void highlightTheLastLineAtOrBeforeTheKey() {
        LogList log = new LogList();
        log.add("", "a", null, 1000);
        log.add("", "b", null, 2000);
        log.add("", "c", null, 3000);
        assertEquals(-1, log.highlightedLine());
        log.setHighlight(2500);
        assertEquals(1, log.highlightedLine());
        log.setHighlight(500);
        assertEquals(-1, log.highlightedLine());
        log.setHighlight(3000);
        assertEquals(2, log.highlightedLine());
    }
}
