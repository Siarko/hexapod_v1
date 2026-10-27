package pl.siarko.sketch.uiLib.element;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/** docs/uilib.md U14: a dropdown's option picked from code shows its label */
class DropdownSelectTest {

    @Test
    void selectSetsTheValueAndTheLabel() {
        DropdownList list = new DropdownList();
        list.addOption("2S", "2");
        list.addOption("3S uncal.", "3");
        int[] calls = {0};
        list.onOptionSelect(event -> calls[0]++);
        assertTrue(list.select("3"));
        assertEquals("3", list.getValue());
        assertEquals("3S uncal.", list.getText());
        assertEquals(0, calls[0]);   // not a user's pick
        assertFalse(list.select("4"));
        assertEquals("3", list.getValue());
    }
}
