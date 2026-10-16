package pl.siarko.sketch.uiLib.view;

import processing.core.PApplet;

public interface IView {

    boolean isActive();

    void draw(PApplet sketch);
}
