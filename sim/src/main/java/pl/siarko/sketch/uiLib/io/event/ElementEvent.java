package pl.siarko.sketch.uiLib.io.event;

import pl.siarko.sketch.uiLib.element.Element;

public class ElementEvent {

    /**
     * Event emiter object
     */
    private Element emitter;

    /**
     * Event ID
     */
    private IElementEventType ID;

    public ElementEvent(){}

    public ElementEvent(Element emitter, IElementEventType ID) {
        this.emitter = emitter;
        this.ID = ID;
    }

    public Element getEmitter() {
        return emitter;
    }

    public ElementEvent setEmitter(Element emitter) {
        this.emitter = emitter;
        return this;
    }

    public IElementEventType getID() {
        return ID;
    }

    public ElementEvent setID(IElementEventType ID) {
        this.ID = ID;
        return this;
    }
}
