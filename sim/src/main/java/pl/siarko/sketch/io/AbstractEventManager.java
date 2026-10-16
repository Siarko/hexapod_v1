package pl.siarko.sketch.io;

import javax.print.attribute.HashAttributeSet;
import java.util.ArrayDeque;

public abstract class AbstractEventManager<HandlerType, EventType> {

    private final ArrayDeque<HandlerType> handlers = new ArrayDeque<>();

    public void addHandler(HandlerType eventHandler){
        this.handlers.add(eventHandler);
    }

    /**
     * if any handler returns true -> event is consumed
     * @param event to be consumed by handlers
     */
    public void dispatch(EventType event){
        for (HandlerType handler : this.handlers) {
            if(this.handle(handler, event)){
                break;
            }
        }
    }

    protected abstract boolean handle(HandlerType handler, EventType eventType);
}
