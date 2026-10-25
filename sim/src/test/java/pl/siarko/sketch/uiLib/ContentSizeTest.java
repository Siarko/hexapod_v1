package pl.siarko.sketch.uiLib;

import org.junit.jupiter.api.Test;
import pl.siarko.sketch.uiLib.container.FlatContainer;
import pl.siarko.sketch.uiLib.container.ScrollContainer;
import pl.siarko.sketch.uiLib.element.Label;
import pl.siarko.sketch.util.unit.Auto;
import pl.siarko.sketch.util.unit.Percent;
import pl.siarko.sketch.util.unit.Pixel;
import pl.siarko.sketch.util.unit.Unit;

import static org.junit.jupiter.api.Assertions.*;

/** FlatContainer.contentSize, the "auto" size (docs/uilib.md U2) and ScrollContainer's range (U5) */
class ContentSizeTest {

    @Test
    void pixelsPercentsAndTheRest() {
        FlatContainer c = new FlatContainer();
        c.setDirection(FlatContainer.VERTICAL);
        c.add(new Label(), new Pixel(30));
        c.add(new Label(), new Percent(10));
        c.add(new Label());   // the rest: 0 of its own
        assertEquals(30 + 50, c.contentSize(500));
    }

    /** U10: a hidden child takes no space */
    @Test
    void hiddenChildrenTakeNoSpace() {
        FlatContainer c = new FlatContainer();
        c.setDirection(FlatContainer.VERTICAL);
        Label hidden = new Label();
        c.add(hidden, new Pixel(100));
        c.add(new Label(), new Pixel(20));
        hidden.setActive(false);
        assertEquals(20, c.contentSize(500));
    }

    @Test
    void autoIsTheChildsContent() {
        FlatContainer inner = new FlatContainer();
        inner.setDirection(FlatContainer.VERTICAL);
        inner.add(new Label(), new Pixel(18));
        inner.add(new Label(), new Pixel(32));
        FlatContainer outer = new FlatContainer();
        outer.setDirection(FlatContainer.VERTICAL);
        outer.add(new Label(), new Pixel(10));
        outer.add(inner, new Auto());
        assertEquals(10 + 50, outer.contentSize(500));
        // across: no content size
        FlatContainer row = new FlatContainer();
        row.setDirection(FlatContainer.HORIZONTAL);
        row.add(new Label(), new Pixel(20));
        outer.add(row, new Auto());
        assertEquals(60, outer.contentSize(500));
        assertInstanceOf(Auto.class, Unit.fromString("auto"));
    }

    @Test
    void scrollIsClampedToTheContent() {
        ScrollContainer s = new ScrollContainer();
        s.setScroll(100);
        assertEquals(0, s.getScroll());   // nothing drawn yet: nothing to scroll
    }

    /** A view with height="auto" at the bottom (y 100%): as tall as its content, shrinking when a part is hidden */
    @Test
    void viewHeightFromItsContent() {
        FlatContainer content = new FlatContainer();
        content.setDirection(FlatContainer.VERTICAL);
        Label replay = new Label(), log = new Label();
        content.add(replay, new Pixel(104));
        content.add(log, new Pixel(140));
        pl.siarko.sketch.uiLib.view.View view = new pl.siarko.sketch.uiLib.view.View(content,
                new pl.siarko.sketch.util.AABBUnit(new Percent(100), new Percent(100), new Percent(80), new Auto()));
        pl.siarko.sketch.util.AABBInt window = new pl.siarko.sketch.util.AABBInt(0, 0, 1000, 800);
        pl.siarko.sketch.util.AABBInt b = view.resolveBounds(window);
        assertEquals(244, b.getSY());
        assertEquals(800 - 244, b.getPY());
        replay.setActive(false);
        b = view.resolveBounds(window);
        assertEquals(140, b.getSY());
        assertEquals(800 - 140, b.getPY());
    }
}
