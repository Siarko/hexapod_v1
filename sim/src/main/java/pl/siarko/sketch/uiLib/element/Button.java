package pl.siarko.sketch.uiLib.element;

import pl.siarko.sketch.uiLib.io.event.IEventHandler;
import pl.siarko.sketch.uiLib.io.event.IOEvent;
import pl.siarko.sketch.uiLib.style.TextAlign;
import pl.siarko.sketch.uiLib.style.color.Background;
import processing.core.PConstants;
import processing.event.MouseEvent;

import java.awt.*;

public class Button extends Label{

    private IEventHandler eventHandler = null;

    public String getText() {
        return get();
    }

    public Button setText(String text) {
        this.set(text);
        return this;
    }

    public Button(){
        this.setText("Button");
        this.getStyleContainer()
                .set(new TextAlign().setHorizontal(PConstants.CENTER), true)
                .set(new Background(new Color(68, 68, 68)), true)
                .set(new Background(new Color(27, 137, 186)).addModifier("hover"), true);
    }

    public Button setOnClick(IEventHandler eventHandler) {
        this.eventHandler = eventHandler;
        return this;
    }

    @Override
    protected void mouseEvent(MouseEvent event) {
        if(event.getAction() == MouseEvent.CLICK){
            this.callClickHandler(new IOEvent(this));
        }
    }

    protected void callClickHandler(IOEvent event){
        if(this.eventHandler != null){
            this.eventHandler.handle(event);
        }
    }
}
