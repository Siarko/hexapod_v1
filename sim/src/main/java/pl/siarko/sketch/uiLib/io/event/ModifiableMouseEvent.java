package pl.siarko.sketch.uiLib.io.event;

import processing.event.MouseEvent;

public class ModifiableMouseEvent extends MouseEvent {

    public ModifiableMouseEvent(MouseEvent event){
        this(
                event.getNative(),
                event.getMillis(),
                event.getAction(),
                event.getModifiers(),
                event.getX(),
                event.getY(),
                event.getButton(),
                event.getCount()
        );
    }

    public ModifiableMouseEvent(Object nativeObject, long millis, int action, int modifiers, int x, int y, int button, int count) {
        super(nativeObject, millis, action, modifiers, x, y, button, count);
    }

    public ModifiableMouseEvent setNativeObject(Object nativeObject){
        this.nativeObject = nativeObject;
        return this;
    }

    public ModifiableMouseEvent setMillis(long millis){
        this.millis = millis;
        return this;
    }

    public ModifiableMouseEvent setAction(int action){
        this.action = action;
        return this;
    }

    public ModifiableMouseEvent setModifiers(int modifiers){
        this.modifiers = modifiers;
        return this;
    }

    public ModifiableMouseEvent setX(int x){
        this.x = x;
        return this;
    }

    public ModifiableMouseEvent setY(int y){
        this.y = y;
        return this;
    }

    public ModifiableMouseEvent setButton(int button){
        this.button = button;
        return this;
    }

    public ModifiableMouseEvent setCount(int count){
        this.count = count;
        return this;
    }


}
