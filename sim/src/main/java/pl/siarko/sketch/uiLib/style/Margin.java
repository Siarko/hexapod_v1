package pl.siarko.sketch.uiLib.style;

import pl.siarko.sketch.uiLib.element.Element;
import pl.siarko.sketch.util.AABBInt;
import processing.core.PApplet;

/**
 * Margin set on element "belongs" to element - it's shrinking element's draw area
 */
public class Margin extends GfxStyle {

    private int l = 0, r = 0, u = 0, d = 0;

    public GfxStyle set(int l, int r, int u, int d){
        this.setLeft(l);
        this.setRight(r);
        this.setUp(u);
        this.setDown(d);
        return this;
    }

    public GfxStyle set(int value){
        this.set(value,value,value,value);
        return this;
    }

    public GfxStyle set(int vert, int hor){
        this.set(vert,vert, hor,hor);
        return this;
    }

    public GfxStyle setLeft(int left){
        this.l = left;
        return this;
    }
    public GfxStyle setRight(int right){
        this.r = right;
        return this;
    }
    public GfxStyle setUp(int up){
        this.u = up;
        return this;
    }
    public GfxStyle setDown(int down){
        this.d = down;
        return this;
    }

    public int getL() {
        return l;
    }

    public int getR() {
        return r;
    }

    public int getU() {
        return u;
    }

    public int getD() {
        return d;
    }

    @Override
    public void apply(PApplet sketch, Element element) { }

    public AABBInt calculateBounds(AABBInt parent) {
        return new AABBInt(
                parent.getPX()+getL(),
                parent.getPY()+getU(),
                parent.getSX()-getR()-getL(),
                parent.getSY()-getD()-getU()
        );
    }

    @Override
    public String toString() {
        return "Margin{" +
                "l=" + l +
                ", r=" + r +
                ", u=" + u +
                ", d=" + d +
                '}';
    }
}
