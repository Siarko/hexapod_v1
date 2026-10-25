package pl.siarko.sketch.uiLib;

import org.junit.jupiter.api.Test;
import pl.siarko.sketch.uiLib.container.FlatContainer;
import pl.siarko.sketch.uiLib.element.Button;
import pl.siarko.sketch.uiLib.element.Label;

import static org.junit.jupiter.api.Assertions.*;

/** docs/uilib.md U8 (disabled, inherited from the container) and U9 (the tooltip says why) */
class DisabledTooltipTest {

    @Test
    void aDisabledContainerDisablesWhatIsInside() {
        FlatContainer section = new FlatContainer();
        Button button = new Button();
        section.add(button);
        assertFalse(button.isDisabled());
        section.setDisabled("Walk mode only");
        assertTrue(button.isDisabled());
        assertFalse(button.hasFlag("disabled"));   // its own flag untouched: enabled again with the section
        assertEquals("Walk mode only", button.getDisabledReason());
        section.setDisabled((String) null);
        assertFalse(button.isDisabled());
        assertNull(button.getDisabledReason());
    }

    @Test
    void theTooltipSaysWhyThenWhatItIs() {
        Label label = new Label();
        assertNull(label.getTooltipText());
        label.setTooltip("the robot's battery");
        assertEquals("the robot's battery", label.getTooltipText());
        label.setDisabled("no reading: servo power off");
        assertEquals("no reading: servo power off\n\nthe robot's battery", label.getTooltipText());
        label.setDisabled(false);
        assertEquals("the robot's battery", label.getTooltipText());
    }

    @Test
    void theNearestDisabledContainersReason() {
        FlatContainer outer = new FlatContainer(), inner = new FlatContainer();
        Label label = new Label();
        outer.add(inner);
        inner.add(label);
        outer.setDisabled("not connected");
        inner.setDisabled("Manual mode only");
        assertEquals("Manual mode only", label.getDisabledReason());
        inner.setDisabled((String) null);
        assertEquals("not connected", label.getDisabledReason());
    }

    /** U11: read only - not interactive, not disabled (not greyed out), the reason as the tooltip */
    @Test
    void readOnly() {
        FlatContainer sticks = new FlatContainer();
        Button reset = new Button();
        sticks.add(reset);
        sticks.setReadOnly("the recording's sticks");
        assertTrue(reset.isReadOnly());
        assertFalse(reset.isInteractive());
        assertFalse(reset.isDisabled());
        assertEquals("the recording's sticks", reset.getTooltipText());
        sticks.setReadOnly(null);
        assertTrue(reset.isInteractive());
        assertNull(reset.getTooltipText());
    }
}
