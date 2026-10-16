package pl.siarko.sketch.util.unit;

public class Pixel extends Unit{

    public Pixel(Unit p) {
        super(p.get(), "px");
    }

    public Pixel(int value) {
        super(value, "px");
    }

    public Pixel() {
        super(0, "px");
    }
}
