package pl.siarko.sketch.uiLib.element;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/** docs/uilib.md U13: a masked Input draws a star per character, its value stays the text */
class InputMaskTest {

    @Test
    void maskedShowsStarsAndKeepsTheText() {
        Input input = new Input();
        input.set("haslo 123");
        assertEquals("haslo 123", input.shownText());
        input.setMasked(true);
        assertEquals("*********", input.shownText());
        assertEquals("haslo 123", input.get());
        input.addChars("!");
        assertEquals("**********", input.shownText());
        input.setMasked(false);
        assertEquals("haslo 123!", input.shownText());
    }
}
