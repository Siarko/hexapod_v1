package pl.siarko.sketch.util.unit;

/**
 * A child's size from its content (docs/uilib.md U2; XML size="auto"): a FlatContainer of the parent's direction -
 * the sum of its children's own sizes (FlatContainer.contentSize); anything else 0
 */
public class Auto extends Unit {

    public Auto() {
        super(0, "auto");
    }
}
