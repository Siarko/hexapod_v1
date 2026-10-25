package pl.siarko.sketch.uiLib.container;

import pl.siarko.sketch.uiLib.element.Element;
import pl.siarko.sketch.util.AABBInt;
import pl.siarko.sketch.util.unit.Percent;
import pl.siarko.sketch.util.unit.Auto;
import pl.siarko.sketch.util.unit.Pixel;
import pl.siarko.sketch.util.unit.Unit;
import processing.core.PApplet;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.Map;

public class FlatContainer extends Container{

    public static final int HORIZONTAL = 0;
    public static final int VERTICAL = 1;

    private int direction = VERTICAL;

    private LinkedHashMap<Element, Unit> children = new LinkedHashMap<>();

    public FlatContainer add(Element element, Unit size){
        this.children.put(element, size);
        this.flushChildrenCache();
        element.onAddedToParent(this);
        return this;
    }
    public FlatContainer add(Element element){
        return this.add(element, null);
    }


    @Override
    public void draw(PApplet sketch, AABBInt area) {
        sketch.rect(area.getPX(), area.getPY(), area.getSX(), area.getSY());

        for (Map.Entry<Element, AABBInt> set: this.subdivide(area).entrySet()){
            set.getKey().drawWrapper(sketch, set.getValue());
        }
    }

    @Override
    protected ArrayList<Element> buildChildrenCache() {
        ArrayList<Element> result = new ArrayList<>();
        for (Map.Entry<Element, Unit> entry : children.entrySet()) {
            result.add(entry.getKey());
        }
        return result;
    }

    private HashMap<Element, AABBInt> subdivide(AABBInt parent){
        HashMap<Element, AABBInt> result = new HashMap<>();
        int maxSize = getDirection() == HORIZONTAL ? parent.getSX() : parent.getSY();
        int offset = getDirection() == HORIZONTAL ? parent.getPX() : parent.getPY();
        Totals totals = this.calcTotals(maxSize);
        for (Map.Entry<Element, Unit> entry : children.entrySet()) {
            if(!entry.getKey().isActive()){continue;}
            int size = this.getSize(entry.getKey(), entry.getValue(), totals);
            result.put(entry.getKey(), this.calcAABB(parent, size, offset));
            offset += size;
        }
        return result;
    }

    private AABBInt calcAABB(AABBInt parent, int size, int offset){
        AABBInt aabb = new AABBInt();
        if(getDirection() == HORIZONTAL){
            aabb.setPY(parent.getPY());
            aabb.setSY(parent.getSY());
            aabb.setPX(offset);
            aabb.setSX(size);
        }else {
            aabb.setPX(parent.getPX());
            aabb.setSX(parent.getSX());
            aabb.setPY(offset);
            aabb.setSY(size);
        }
        return aabb;
    }

    private int getSize(Element child, Unit value, Totals totals) {
        if(value instanceof Auto){
            return autoSize(child, totals.maxSize);
        }else if(value instanceof Pixel){
            return value.get();
        }else if(value instanceof Percent){
            return ((Percent) value).multiply(totals.maxSize);
        }else{
            return totals.freeSpace/totals.nullCount;
        }

    }

    public Totals calcTotals(int maxSize){
        Totals totals = new Totals();
        totals.maxSize = maxSize;
        for (Map.Entry<Element, Unit> entry : children.entrySet()) {
            if(!entry.getKey().isActive()){continue;}   // a hidden child takes no space (U10)
            if(entry.getValue() instanceof Pixel){
                totals.totalPixelCount += entry.getValue().get();
            }
            if(entry.getValue() instanceof Auto){
                totals.totalPixelCount += autoSize(entry.getKey(), maxSize);
            }
            if(entry.getValue() instanceof Percent){
                totals.totalPercentCount.set(totals.totalPercentCount.get()+entry.getValue().get());
            }
            if(entry.getValue() == null){
                totals.nullCount++;
            }
        }
        totals.bake();
        return totals;
    }

    /**
     * The children's own sizes along the direction, px: pixels as they are, percents of `available`; a child sized
     * "the rest" counts 0 (ScrollContainer: what doesn't fit scrolls)
     */
    public int contentSize(int available) {
        int size = 0;
        for (Map.Entry<Element, Unit> entry : children.entrySet()) {
            if (!entry.getKey().isActive()) {
                continue;
            }
            if (entry.getValue() instanceof Auto) {
                size += autoSize(entry.getKey(), available);
            } else if (entry.getValue() instanceof Pixel) {
                size += entry.getValue().get();
            } else if (entry.getValue() instanceof Percent) {
                size += ((Percent) entry.getValue()).multiply(available);
            }
        }
        return size;
    }

    /** A size="auto" child: its content along this direction (a FlatContainer of the same direction), else 0 */
    private int autoSize(Element child, int available) {
        return child instanceof FlatContainer f && f.getDirection() == getDirection() ? f.contentSize(available) : 0;
    }

    public int getDirection() {
        return direction;
    }

    public void setDirection(int direction) {
        this.direction = direction;
    }

    class Totals{
        //count of null sizes
        public int nullCount = 0;

        //sums
        public int totalPixelCount = 0;
        public Percent totalPercentCount = new Percent(0);

        public int freeSpace = 0;
        public int maxSize = 0;

        public void bake(){
            freeSpace = maxSize-(totalPercentCount.multiply(maxSize))-totalPixelCount;
        }
    }

}
