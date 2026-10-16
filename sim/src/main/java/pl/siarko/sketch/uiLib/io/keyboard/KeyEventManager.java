package pl.siarko.sketch.uiLib.io.keyboard;

import pl.siarko.sketch.uiLib.element.Element;
import pl.siarko.sketch.uiLib.io.event.IKeyEventHandler;
import processing.event.KeyEvent;

import java.util.ArrayDeque;

public class KeyEventManager implements IKeyEventHandler{

    protected ArrayDeque<IKeyEventHandler> handlers = new ArrayDeque<>();

    private static Element focusedElement = null;

    public ArrayDeque<IKeyEventHandler> getHandlers() {
        return handlers;
    }

    public KeyEventManager addHandler(IKeyEventHandler handler){
        this.handlers.add(handler);
        return this;
    }

    public KeyEventManager setHandlers(ArrayDeque<IKeyEventHandler> handlers) {
        this.handlers = handlers;
        return this;
    }

    public static Element getFocusedElement() {
        return focusedElement;
    }

    public static void setFocusedElement(Element focusedElement) {
        if(KeyEventManager.getFocusedElement() != null){
            KeyEventManager.getFocusedElement().removeFlag(Element.FLAG_FOCUSED);
        }
        focusedElement.addFlag(Element.FLAG_FOCUSED);
        KeyEventManager.focusedElement = focusedElement;
    }

    @Override
    public boolean handleKeyEvent(KeyEvent event) {
        for (IKeyEventHandler handler : this.getHandlers()) {
            if(handler instanceof Element && (
                    !((Element) handler).hasFlag(Element.FLAG_FOCUSED) ||
                    ((Element) handler).hasFlag(Element.FLAG_DISABLED)
            )){
                continue;
            }
            if(handler.handleKeyEvent(event)){
                return true;
            }
        }
        return false;
    }
}
