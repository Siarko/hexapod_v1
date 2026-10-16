package pl.siarko.sketch.uiLib.container;

import pl.siarko.sketch.uiLib.element.Element;
import pl.siarko.sketch.util.AABBInt;
import pl.siarko.sketch.util.Vector2;
import pl.siarko.sketch.util.unit.Percent;
import pl.siarko.sketch.util.unit.Pixel;
import pl.siarko.sketch.util.unit.Unit;
import processing.core.PApplet;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.Map;

public class GridContainer extends Container {

    protected HashMap<Integer, HashMap<Integer, Element>> children = new HashMap<>();

    protected Vector2<Unit> cellSize = new Vector2<>(new Percent(100), new Percent(100));

    public GridContainer() {
    }

    public GridContainer set(int x, int y, Element element) {
        if (!this.children.containsKey(y)) {
            this.children.put(y, new HashMap<>());
        }
        this.children.get(y).put(x, element);
        this.flushChildrenCache();
        element.onAddedToParent(this);
        return this;
    }

    public Element get(int x, int y) {
        if (!this.children.containsKey(y)) {
            return null;
        }
        return this.children.get(y).get(x);
    }

    @Override
    public void draw(PApplet sketch, AABBInt area) {
        sketch.rect(area.getPX(), area.getPY(), area.getSX(), area.getSY());
        int cols = getCols();
        int rows = getRows();
        for (int y = 0; y < rows; y++) {
            for (int x = 0; x < cols; x++) {
                Element e = get(x, y);
                if (e == null) {
                    continue;
                }
                AABBInt subarea = subdivide(area, cols, rows, x, y);
                e.drawWrapper(sketch, subarea);
            }
        }
    }

    private AABBInt subdivide(AABBInt parent, int cols, int rows, int x, int y) {
        int sx = parent.getSX() / cols;
        int sy = parent.getSY() / rows;
        AABBInt result = new AABBInt();
        result.setPosition(new Vector2<>(sx * x, sy * y));
        result.setSize(new Vector2<>(sx, sy));
        return result;
    }

    @Override
    protected AABBInt calculateBounds(AABBInt parent) {
        AABBInt result = super.calculateBounds(parent);
        result = this.calculateCellBounds(result);
        return result;
    }

    protected AABBInt calculateCellBounds(AABBInt parent) {
        if (this.cellSize.getX() instanceof Pixel) {
            parent.setSX(cellSize.getX().get() * getCols());
        } else {
            Percent p = (Percent) cellSize.getX();
            parent.setSX(p.multiply(parent.getSX()));
        }
        if (this.cellSize.getY() instanceof Pixel) {
            parent.setSY(cellSize.getY().get() * getRows());
        } else {
            Percent p = (Percent) cellSize.getY();
            parent.setSY(p.multiply(parent.getSY()));
        }
        return parent;
    }

    @Override
    public ArrayList<Element> buildChildrenCache() {
        ArrayList<Element> elements = new ArrayList<>();
        for (Map.Entry<Integer, HashMap<Integer, Element>> entry : this.children.entrySet()) {
            if (entry.getValue() == null) {
                continue;
            }
            for (Map.Entry<Integer, Element> e : entry.getValue().entrySet()) {
                if (e.getValue() != null) {
                    elements.add(e.getValue());
                }
            }
        }
        return elements;
    }

    protected int getRows() {
        int r = 0;
        for (Map.Entry<Integer, HashMap<Integer, Element>> entry : this.children.entrySet()) {
            if (entry.getKey() > r) {
                r = entry.getKey();
            }
        }
        return r;
    }

    protected int getCols() {
        int r = 0;
        for (Map.Entry<Integer, HashMap<Integer, Element>> entry : this.children.entrySet()) {
            if (entry.getValue() == null) {
                continue;
            }
            for (Map.Entry<Integer, Element> entry1 : entry.getValue().entrySet()) {
                if (entry1.getKey() > r) {
                    r = entry1.getKey();
                }
            }
        }
        return r;
    }
}
