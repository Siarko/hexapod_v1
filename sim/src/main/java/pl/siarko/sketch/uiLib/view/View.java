package pl.siarko.sketch.uiLib.view;

import pl.siarko.sketch.uiLib.container.FlatContainer;
import pl.siarko.sketch.util.unit.Auto;
import pl.siarko.sketch.uiLib.container.Container;
import pl.siarko.sketch.uiLib.container.FillContainer;
import pl.siarko.sketch.uiLib.element.Element;
import pl.siarko.sketch.util.AABBInt;
import pl.siarko.sketch.util.AABBUnit;
import pl.siarko.sketch.util.unit.Percent;
import pl.siarko.sketch.util.unit.Pixel;
import processing.core.PApplet;
import processing.event.MouseEvent;

import java.util.ArrayDeque;
import java.util.ArrayList;

public class View extends Container {

    protected Container container;

    private ArrayDeque<IDrawable> topRenders = new ArrayDeque<>();

    public View() {
        this(new FillContainer());
    }

    public View(Container container) {
        this(
                container,
                new AABBUnit(new Pixel(0), new Pixel(0), new Percent(100), new Percent(100))
        );
        this.container.setView(this);
    }

    public View(Container container, AABBUnit aabb) {
        this.bounds = aabb;
        this.container = container;
    }

    public View setContainer(Container container) {
        this.container = container;
        this.container.setView(this);
        return this;
    }

    public Container getContainer() {
        return container;
    }

    public boolean isMouseInAABB(AABBInt parent, int x, int y) {
        if(this.bounds == null){
            return false;
        }
        return this.resolveBounds(parent).isPixelInBound(x, y);
    }

    /**
     * Its area in the parent's: the bounds, a height="auto" taken from the content (docs/uilib.md U2 - a vertical
     * FlatContainer's contentSize: the view shrinks when parts of it are hidden)
     */
    public AABBInt resolveBounds(AABBInt parent) {
        if (this.bounds.getSY() instanceof Auto && this.container instanceof FlatContainer f
                && f.getDirection() == FlatContainer.VERTICAL) {
            return new AABBUnit(bounds.getPX(), bounds.getPY(), bounds.getSX(), new Pixel(f.contentSize(parent.getSY())))
                    .calculate(parent);
        }
        return this.bounds.calculate(parent);
    }

    public void draw(PApplet sketch, AABBInt area) {
        if (this.container == null || this.bounds == null) {
            return;
        }
        sketch.push();
        container.drawWrapper(sketch, this.resolveBounds(area));
        this.renderTop(sketch);
        sketch.pop();
    }


    /**
     * All top renderers are rendered AFTER normal element drawing is completed
     * Example: DropdownList
     * @param renderer implementing IDrawable
     */
    public void addTopRenderer(IDrawable renderer){
        if(!this.topRenders.contains(renderer)){
            this.topRenders.add(renderer);
        }
    }

    private void renderTop(PApplet sketch){
        for (IDrawable renderer : this.topRenders) {
            renderer.drawOnTop(sketch);
        }
    }

    public boolean handleMouseUpdate(MouseEvent event){
        if(this.sendTopMouseEvent(event)){
            return true;
        }
        if (this.container != null) {
            return this.container.receiveChildMouseEvent(event, this);
        }
        return false;
    }

    @Override
    protected ArrayList<Element> buildChildrenCache() {
        ArrayList<Element> result = new ArrayList<>();
        if(this.container != null){
            result.add(this.container);
        }
        return result;
    }

    /** To the top renderers (an open dropdown's list) - may lie outside the view's bounds (GUI.mouseEvent) */
    public boolean sendTopMouseEvent(MouseEvent event) {
        //TODO currently not handling Enter/Exit events -> Should use more general approach as for receiveChildMouseEvent
        for (IDrawable handler : this.topRenders) {
            if(handler.receiveTopMouseEvent(event)){
                return true;
            }
        }
        return false;
    }

}
