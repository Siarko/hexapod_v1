package pl.siarko.sketch.io;

import pl.siarko.sketch.io.handlers.IMouseEventHandler;
import processing.core.PApplet;
import processing.event.MouseEvent;

public class MouseEventManager extends AbstractEventManager<IMouseEventHandler, MouseEvent> {

    public MouseEventManager(PApplet sketch){
        sketch.registerMethod("mouseEvent", this);
    }

    public void mouseEvent(MouseEvent event){
        this.dispatch(event);
    }

    @Override
    protected boolean handle(IMouseEventHandler handler, MouseEvent event) {
        return handler.mouseEvent(event);
    }

    public enum ACTION{
        DOWN(1), UP(2), MOVE(5), DRAG(4);

        private final int id;

        ACTION(int id){
            this.id = id;
        }

        public boolean equals(int id){
            return this.id == id;
        }
    }
}
