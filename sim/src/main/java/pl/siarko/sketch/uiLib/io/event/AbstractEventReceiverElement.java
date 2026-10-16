package pl.siarko.sketch.uiLib.io.event;

import pl.siarko.sketch.uiLib.element.Element;

/**
 * Used for receiving ElementEvents
 */
public abstract class AbstractEventReceiverElement {

    Class<?extends Element> emitterFilter = null;

    IElementEventType typeFilter = null;

    /**
     * Override for custom comparison
     * @param compareType Type given by executor to compare tu
     * @return true on successful match
     */
    public boolean filterEmitter(Element compareType){
        return emitterFilter == null || this.emitterFilter.equals(compareType.getClass());
    }

    /**
     * Override for custom comparison
     * @param compareType Type given by executor to compare tu
     * @returntrue on successful match
     */
    public boolean filterType(IElementEventType compareType){
        return this.typeFilter == null || this.typeFilter.equals(compareType);
    }

    /**
     * Executed by event receiver (executor)
     * @param event Event created by Emitter
     * @return true if event propagation should stop
     */
    public abstract boolean receive(ElementEvent event);

    /**
     * Set this filter to filter by emitter class
     * @param emitterFilter Element class to compare to (e.g. Checkbox.class)
     */
    public void setEmitterFilter(Class<? extends Element> emitterFilter){
        this.emitterFilter = emitterFilter;
    }

    /**
     * Set this filter to filter by Event type (Checkbox.EVENT.X)
     * @param typeFilter Event Type enum extending IElementEventType
     */
    public void setTypeFilter(IElementEventType typeFilter){
        this.typeFilter = typeFilter;
    }
}
