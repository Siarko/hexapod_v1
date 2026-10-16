package pl.siarko.sketch.uiLib.container;

import pl.siarko.sketch.uiLib.element.Element;
import pl.siarko.sketch.uiLib.io.event.ElementEvent;
import pl.siarko.sketch.uiLib.io.event.IElementEventType;
import pl.siarko.sketch.uiLib.style.BorderWeight;
import pl.siarko.sketch.uiLib.view.View;
import pl.siarko.sketch.util.AABBInt;
import processing.core.PApplet;
import processing.event.KeyEvent;
import processing.event.MouseEvent;

import java.util.ArrayList;

public abstract class Container extends Element {

    /**
     * Child elements cache, returned by getChildren()
     */
    protected ArrayList<Element> childrenCache = null;

    public Container(){
        this.getStyleContainer().set(new BorderWeight(0), true);
    }

    /**
     * Must call child drawWrappers!
     * @param sketch
     * @param area parent (View/Container) area
     */
    public abstract void draw(PApplet sketch, AABBInt area);

    /**
     * Must pass event to children and use this.passChildMouseEvent() for passing event
     * @param event
     * @return if event propagation should be stopped
     */
    public boolean notifyChildren(MouseEvent event){
        for (Element child: this.getChildren()) {
            if(child.isActive() && child.receiveChildMouseEvent(event, this)){
                return true;
            }
        }
        return false;
    }

    /**
    * Passes keyboard event to children
    * */
    public boolean notifyChildren(KeyEvent event){
        for (Element child: this.getChildren()) {
            if(child.handleKeyUpdate(event)){
                return true;
            }
        }
        return false;
    }

    /**
     * Executes native Element handler and notifies children with event
     * @param event mouse event
     * @return if event propagation should be stopped
     */
    @Override
    public boolean handleMouseUpdate(MouseEvent event) {
        if(!super.handleMouseUpdate(event)){
            return this.notifyChildren(event);
        }
        return false;
    }

    @Override
    public boolean handleKeyUpdate(KeyEvent event) {
        if(!super.handleKeyUpdate(event)){
            return this.notifyChildren(event);
        }
        return false;
    }

    public Container setView(View view) {
        if(view != null){
            this.view = view;
            this.setChildrenView();
        }
        return this;
    }

    protected void flushChildrenCache(){
        this.flushChildrenCache(true);
    }
    protected void flushChildrenCache(boolean refreshChildView){
        this.childrenCache = null;
        if(refreshChildView){
            this.setChildrenView();
        }
    }

    public ArrayList<Element> getChildren(){
        if(this.childrenCache == null){
            this.childrenCache = this.buildChildrenCache();
        }
        return this.childrenCache;
    }

    protected abstract ArrayList<Element> buildChildrenCache();

    /**
     * Wrapper method for sending element events
     * @param emitter Emitter element of event
     * @param ID identifier of event
     */
    public void broadcastEvent(Element emitter, IElementEventType ID){
        ElementEvent event = new ElementEvent(emitter, ID);
        this.receiveElementEvent(event);
    }

    /**
     * @param event Element event
     * @return if propagation should be stopped
     */
    @Override
    public boolean receiveElementEvent(ElementEvent event) {
        if(!super.receiveElementEvent(event)){
            for (Element child: this.getChildren()) {
                if(child.receiveElementEvent(event)){
                    return true;
                }
            }
        }
        return false;
    }

    /**
     * Children must have access to parent View
     */
    protected void setChildrenView(){
        for (Element child: this.getChildren()) {
            child.setView(view);
            child.setParent(this);
        }
    }

    /**
     * @param id ID of searched element
     * @return Element or null if not found
     */
    public Element getById(String id){
        if(this.getId().equals(id)){ return this; }
        for (Element child : this.getChildren()) {
            Element el = child.getById(id);
            if(el != null){
                return el;
            }
        }
        return null;
    }

    /**
     * @param name Name of searched attribute
     * @param value Name of searched attribute
     * @return Element or null if not found
     */
    @Override
    public ArrayList<Element> getByAttribute(String name, String value){
        ArrayList<Element> result = new ArrayList<>();
        if(this.hasAttribute(name, value)){
            result.add(this);
        }
        for (Element child : this.getChildren()) {
            ArrayList<Element> subresult = child.getByAttribute(name, value);
            if(subresult != null){
                result.addAll(subresult);
            }
        }
        return result;
    }

    /**
     * Usually event propagation shouldn't be stopped for containers,
     * we want to pass it to children
     * @param event mouse event
     * @return if event propagation should be stopped
     */
    @Override
    protected boolean preventMouseEventPropagate(MouseEvent event) {
        return false;
    }

}
