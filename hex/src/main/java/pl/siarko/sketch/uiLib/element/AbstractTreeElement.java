package pl.siarko.sketch.uiLib.element;

import java.util.HashMap;

public abstract class AbstractTreeElement {

    /**
     * Last element that had mouse event passed to
     * Used for sending mouse exit event
     */
    protected Element lastHoverElement = null;
    /**
     * Identifier of element
     */
    protected String id = "";
    /**
     * Is element active -> Rendered
     */
    protected boolean active = true;

    /**
     * Set of element attributes
     */
    protected HashMap<String, String> attributeSet = new HashMap<>();

    /**
     * @param name Name of attribute
     * @param value value of attribute
     * @return this element
     */
    public AbstractTreeElement setAttribute(String name, String value){
        this.attributeSet.put(name, value);
        return this;
    }

    /**
     * @param name Name of custom attribute
     * @return Custom attribute value or empty string
     */
    public String getAttribute(String name){
        if(this.attributeSet.containsKey(name)){
            return this.attributeSet.get(name);
        }
        return "";
    }

    /**
     * @param name Custom attribute name
     * @return If custom attribute exist
     */
    public boolean hasAttribute(String name){
        return this.attributeSet.containsKey(name);
    }

    /**
     * @param name Custom attribute name
     * @return If custom attribute exist
     */
    public boolean hasAttribute(String name, String value){
        return this.hasAttribute(name) && this.getAttribute(name).equals(value);
    }

    public String getId() {
        return id;
    }

    public AbstractTreeElement setId(String id) {
        if(id == null){ id = "";}
        this.id = id;
        return this;
    }

    /**
     * Disabled elements are not drawn
     * @return is element disabled
     */
    public boolean isActive() {
        return this.active;
    }

    public AbstractTreeElement setActive(boolean state) {
        this.active = state;
        return this;
    }

    public Element getLastHoverElement() {
        return lastHoverElement;
    }

    public void setLastHoverElement(Element lastHoverElement) {
        this.lastHoverElement = lastHoverElement;
    }
}
