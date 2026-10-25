package pl.siarko.sketch.uiLib;

import org.junit.jupiter.api.Test;
import pl.siarko.sketch.uiLib.style.TextAlign;

import java.util.List;
import java.util.function.ToIntFunction;

import static org.junit.jupiter.api.Assertions.assertEquals;

/** TextAlign.layoutLines (docs/uilib.md U1, U6): lines that fit the area, broken between words */
class TextLayoutTest {

    /** 10 px a character */
    private static final ToIntFunction<String> WIDTH = s -> s.length() * 10;

    private static List<String> layout(String text, int maxWidth, int maxLines) {
        return List.copyOf(TextAlign.layoutLines(text, maxWidth, maxLines, WIDTH));
    }

    @Test
    void fitsOnOneLine() {
        assertEquals(List.of("menu 6ms"), layout("menu 6ms", 200, 1));
    }

    @Test
    void breaksBetweenWords() {
        assertEquals(List.of("IMU tilt 0.0", "levelled"), layout("IMU tilt 0.0 levelled", 130, 5));
    }

    @Test
    void aWordLongerThanTheWidthIsBrokenInside() {
        assertEquals(List.of("abcde", "fgh"), layout("abcdefgh", 50, 5));
    }

    @Test
    void newLinesKept() {
        assertEquals(List.of("a", "", "b"), layout("a\n\nb", 100, 5));
    }

    /** U1: the 2026-10-25 IMU line wrapped onto the line below - now cut at the height, an ellipsis within the width */
    @Test
    void moreLinesThanFitEndWithAnEllipsis() {
        assertEquals(List.of("IMU tilt 0.0..."), layout("IMU tilt 0.0 (r -0.1 p -0.1) levelled (auto)", 160, 1));
        assertEquals(List.of("one two", "three..."), layout("one two three four", 80, 2));
    }
}
