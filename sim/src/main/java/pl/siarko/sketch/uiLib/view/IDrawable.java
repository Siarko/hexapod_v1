package pl.siarko.sketch.uiLib.view;

import processing.core.PApplet;
import processing.event.MouseEvent;

public interface IDrawable {
    void drawOnTop(PApplet sketch);

    boolean receiveTopMouseEvent(MouseEvent mouseEvent);
}

