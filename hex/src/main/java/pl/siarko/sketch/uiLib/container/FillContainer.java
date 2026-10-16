package pl.siarko.sketch.uiLib.container;

import pl.siarko.sketch.uiLib.element.Element;
import pl.siarko.sketch.util.AABBInt;
import processing.core.PApplet;

import java.util.ArrayList;

public class FillContainer extends Container{

    private Element child = null;

    public FillContainer(){}

    public FillContainer(Element child){
        this.child = child;
    }

    public void setChild(Element child) {
        this.child = child;
        this.flushChildrenCache();
        this.child.onAddedToParent(this);
    }

    public void draw(PApplet sketch, AABBInt area){
        if(this.child == null){ return; }
        sketch.rect(area.getPX(), area.getPY(), area.getSX(), area.getSY());
        this.child.drawWrapper(sketch, area);
    }

    @Override
    protected ArrayList<Element> buildChildrenCache() {
        ArrayList<Element> result = new ArrayList<>();
        if(this.child != null){
            result.add(this.child);
        }
        return result;
    }

}
