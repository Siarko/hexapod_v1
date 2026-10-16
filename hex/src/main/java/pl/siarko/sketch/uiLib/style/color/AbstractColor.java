package pl.siarko.sketch.uiLib.style.color;


import pl.siarko.sketch.uiLib.style.GfxStyle;

import java.awt.*;

public abstract class AbstractColor extends GfxStyle {

    private java.awt.Color color;

    public AbstractColor(){
        this(0,0,0,255);
    }
    public AbstractColor(Color color){
        this.color = color;
    }
    public AbstractColor(int r, int g, int b){
        this(r,g,b,255);
    }
    public AbstractColor(int r, int g, int b, int a){
        this.color = new java.awt.Color(r,g,b,a);
    }

    public int getR(){
        return this.color.getRed();
    }
    public int getG(){
        return this.color.getGreen();
    }
    public int getB(){
        return this.color.getBlue();
    }
    public int getAlpha(){
        return this.color.getAlpha();
    }

    public Color get() {
        return color;
    }

    public AbstractColor set(int red, int green, int blue){
        this.set(red, green, blue, 255);
        return this;
    }

    public AbstractColor set(int red, int green, int blue, int alpha) {
        this.set(new Color(red, green, blue, alpha));
        return this;
    }

    public AbstractColor set(Color color) {
        this.color = color;
        return this;
    }

    @Override
    public String toString() {
        return super.toString()+"{" +
                "r=" + color.getRed() +
                "g=" + color.getGreen() +
                "b=" + color.getBlue() +
                "a=" + color.getAlpha() +
                '}';
    }
}
