package pl.siarko.sketch.io;

import pl.siarko.sketch.io.handlers.IKeyEventHandler;
import processing.core.PApplet;
import processing.event.KeyEvent;

public class KeyEventManager extends AbstractEventManager<IKeyEventHandler, KeyEvent> {

    public static final int KEYDOWN = 1;
    public static final int KEYUP = 2;

    public KeyEventManager(PApplet sketch){
        sketch.registerMethod("keyEvent", this);
    }

    public void keyEvent(KeyEvent event){
        this.dispatch(event);
    }

    @Override
    protected boolean handle(IKeyEventHandler handler, KeyEvent event) {
        return handler.keyEvent(event);
    }


    public enum ACTION{
        DOWN(1), UP(2);

        private final int id;

        ACTION(int id){
            this.id = id;
        }

        public boolean equals(int id){
            return this.id == id;
        }
    }

    public enum KEY{
        CTRL(17), ALT(18);

        private int id;

        KEY(int id){
            this.id = id;
        }

        public boolean equals(int id){
            return this.id == id;
        }
    }
}
