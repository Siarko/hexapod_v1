package pl.siarko.sketch.uiLib.element;

import pl.siarko.sketch.uiLib.GUI;
import pl.siarko.sketch.uiLib.container.Container;
import pl.siarko.sketch.uiLib.io.event.ElementEvent;
import pl.siarko.sketch.uiLib.io.event.AbstractEventReceiverElement;
import pl.siarko.sketch.uiLib.io.event.IElementEventType;
import pl.siarko.sketch.uiLib.io.event.ModifiableMouseEvent;
import pl.siarko.sketch.uiLib.io.keyboard.KeyEventManager;
import pl.siarko.sketch.uiLib.style.GfxStyle;
import pl.siarko.sketch.uiLib.style.Margin;
import pl.siarko.sketch.uiLib.style.BorderWeight;
import pl.siarko.sketch.uiLib.style.color.Text;
import pl.siarko.sketch.uiLib.style.container.Selector;
import pl.siarko.sketch.uiLib.style.container.StyleContainer;
import pl.siarko.sketch.uiLib.view.View;
import pl.siarko.sketch.util.AABBInt;
import pl.siarko.sketch.util.AABBUnit;
import processing.core.PApplet;
import processing.event.KeyEvent;
import processing.event.MouseEvent;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

public abstract class Element extends AbstractTreeElement {

    public static final String FLAG_FOCUSED = "focus";
    public static final String FLAG_HOVER = "hover";
    public static final String FLAG_DISABLED = "disabled";

    /**
     * Container with GFX properties
     */
    protected StyleContainer styles;
    /**
     * Custom bounds
     */
    protected AABBUnit bounds = null;
    /**
     * Bounds of element for mouse event checks
     */
    protected AABBInt mouseEventBounds = null;
    /**
     * Is mouse hovering on element
     */
    protected boolean mouseHover = false;
    /**
     * Set by parent
     */
    protected View view = null;

    /**
     * Parent of current element
     */
    protected Element parent = null;

    /**
     * State flags -> hover, focus etc.
     */
    protected ArrayDeque<String> flags = new ArrayDeque<>();

    protected KeyEventManager keyEventManager = new KeyEventManager();

    /** setDisabled(reason)'s reason - the tooltip while disabled */
    protected String disabledReason = null;

    /** setReadOnly(reason): read only while not null */
    protected String readOnlyReason = null;

    /** Shown when the mouse rests on the element (docs/uilib.md U9; XML {@code <tooltip>}); null = none */
    protected String tooltip = null;

    /** The shade over a disabled element (the topmost disabled one only - inside, nothing doubles it) */
    public static final java.awt.Color DISABLED_SHADE = new java.awt.Color(25, 25, 25, 150);

    protected int lastEvent = -1;

    /**
     * Additional receivers of abstract events passed around by elements
     */
    protected ArrayList<AbstractEventReceiverElement> eventReceiverElements = new ArrayList<>();

    public Element() {
        this.styles = new StyleContainer(this);
        this.getStyleContainer()
                .set(new BorderWeight(), true)
                .set(new Text(), true);
        //this.addFlag(FLAG_HOVER);
    }

    public Element(String id) {
        this();
        this.setId(id);
    }

    /**
     * @return property container object
     * Contains all visual properties (background;hover color etc)
     */
    public StyleContainer getStyleContainer() {
        return this.styles;
    }

    public <T extends GfxStyle> T getCalculatedStyle(Class<T> type){
        return (T) this.getStyleContainer().getOne(new Selector().getByType(type).getByModifiers(this.flags));
    }

    public <T extends GfxStyle> GfxStyle getCalculatedStyle(Class<T> type, String flavour){
        return this.getStyleContainer().getOne(
                new Selector().getByType(type).getByModifiers(this.flags).getByFlavour(flavour)
        );
    }

    /**
     * For setting custom bounds (in percent,pixels;mixed)
     * Percents are in respect to parent
     * Example:
     * PosX: 50% -> Middle of parent width minus this width -> True center
     * PosY: 50% -> Same as X but vertically
     * SizeX: 20% -> 20% of width of parent
     *
     * @param bounds custom Bounds
     * @return this
     */
    public Element setBounds(AABBUnit bounds) {
        this.bounds = bounds;
        return this;
    }

    public AABBUnit getBounds() {
        return this.bounds;
    }

    public View getView() {
        return view;
    }

    public Element setView(View view) {
        this.view = view;
        return this;
    }

    public Element setParent(Element element){
        this.parent = element;
        return this;
    }

    public Element addFlag(String flag) {
        if (!this.flags.contains(flag)) {
            this.flags.add(flag);
        }
        return this;
    }

    public Element removeFlag(String flag) {
        this.flags.remove(flag);
        return this;
    }

    public boolean hasFlag(String flag) {
        return this.flags.contains(flag);
    }

    public boolean hasAllFlags(String... flag) {
        for (String s : flag) {
            if (!this.hasFlag(s)) {
                return false;
            }
        }
        return true;
    }

    public ArrayDeque<String> getFlags() {
        return flags;
    }

    /**
     * Disable/Enable element -> disabled element is not interactive
     * @param state if element should be disabled
     * @return current Element
     */
    public Element setDisabled(boolean state){
        if(state){
            this.addFlag(Element.FLAG_DISABLED);
        }else{
            this.removeFlag(Element.FLAG_DISABLED);
            this.disabledReason = null;
        }
        return this;
    }

    /**
     * Disabled with the reason (docs/uilib.md U8, U9): greyed out, not interactive, the reason as its tooltip - for
     * the element and everything inside it. @param reason null = enabled again
     */
    public Element setDisabled(String reason){
        this.setDisabled(reason != null);
        this.disabledReason = reason;
        return this;
    }

    public Element setTooltip(String tooltip){
        this.tooltip = tooltip;
        return this;
    }

    public String getTooltip(){
        return tooltip;
    }

    /** What its tooltip shows now: disabled - why (else its own text), enabled - its own text; null = nothing */
    public String getTooltipText(){
        String reason = null;
        if (this.isDisabled()) {
            reason = this.getDisabledReason();
        } else {
            for (Element e = this; e != null && reason == null; e = e.parent) {
                reason = e.readOnlyReason;
            }
        }
        if (reason != null) {
            return tooltip != null ? reason + "\n\n" + tooltip : reason;
        }
        return tooltip;
    }

    /**
     * Read only (docs/uilib.md U11): shows a value it doesn't let change - not interactive, but not greyed out (the
     * value is real: e.g. a recording's sticks); the reason is its tooltip. For it and everything inside it.
     * @param reason null = interactive again
     */
    public Element setReadOnly(String reason){
        this.readOnlyReason = reason;
        return this;
    }

    /** Read only itself or inside a read only container */
    public boolean isReadOnly(){
        for (Element e = this; e != null; e = e.parent) {
            if (e.readOnlyReason != null) {
                return true;
            }
        }
        return false;
    }

    /** Takes the mouse and the keys: neither disabled nor read only */
    public boolean isInteractive(){
        return !isDisabled() && !isReadOnly();
    }

    /** Disabled itself or inside a disabled container (docs/uilib.md U8) */
    public boolean isDisabled(){
        for (Element e = this; e != null; e = e.parent) {
            if (e.hasFlag(FLAG_DISABLED)) {
                return true;
            }
        }
        return false;
    }

    /** Why it is disabled: its own reason or its nearest disabled container's (null: not disabled / none given) */
    public String getDisabledReason(){
        for (Element e = this; e != null; e = e.parent) {
            if (e.hasFlag(FLAG_DISABLED)) {
                return e.disabledReason;
            }
        }
        return null;
    }

    //--- MOUSE EVENT ---

    /**
     * Set on first draw call -> is null at first
     *
     * @return bounds of element for mouse event check
     */
    public AABBInt getMouseEventBounds() {
        return mouseEventBounds;
    }

    /**
     * Can be overridden if custom bounds are used (Check DropdownList for example)
     *
     * @param x coordinate
     * @param y coordinate
     * @return if mouse coords are in element's bounds
     */
    public boolean isMouseInBounds(int x, int y) {
        return this.getMouseEventBounds().isPixelInBound(x, y);
    }

    public void setMouseHover(boolean hover) {
        if (hover) {
            this.addFlag(FLAG_HOVER);
        } else {
            this.removeFlag(FLAG_HOVER);
        }
        this.mouseHover = hover;
    }

    public boolean isMouseHover() {
        return this.mouseHover;
    }
    // --- END MOUSE EVENT ---

    /**
     * Called by parent View/Container. Applied graphic properties (background;hover)
     * Calculates custom bounds (margins;etc)
     *
     * @param sketch
     * @param area   bounds given by parent (View/Container)
     */
    public void drawWrapper(PApplet sketch, AABBInt area) {
        if (this.isActive()) {
            sketch.push();
            if (this.hasFlag(Element.FLAG_HOVER)) {
                GUI.getInstance().getDebugOverlay().add(this);
            }
            this.styles.setElement(this);
            this.styles.applyBasic();
            AABBInt bounds = calculateBounds(area);
            this.draw(sketch, bounds);
            if (this.hasFlag(FLAG_DISABLED) && (parent == null || !parent.isDisabled())) {
                sketch.noStroke();
                sketch.fill(DISABLED_SHADE.getRed(), DISABLED_SHADE.getGreen(), DISABLED_SHADE.getBlue(), DISABLED_SHADE.getAlpha());
                sketch.rect(bounds.getPX(), bounds.getPY(), bounds.getSX(), bounds.getSY());
            }
            sketch.pop();
        }
    }

    /**
     * Modifies bounds if custom bounds/margins are set
     * Used before draw call is executed
     * Can be overridden (look into GridContainer for example)
     *
     * @param parent bounds for this element calculated by parent
     * @return modified bounds
     */
    protected AABBInt calculateBounds(AABBInt parent) {
        if (bounds != null) {
            parent = bounds.calculate(parent);
        } else {
            Margin margin = (Margin) this.styles.getOne(new Margin());
            parent = margin.calculateBounds(parent);
        }
        mouseEventBounds = parent;
        return parent;
    }

    /**
     * called by parent of element when it's time to draw it
     *
     * @param sketch
     * @param area   allowed for element to draw to
     */
    protected abstract void draw(PApplet sketch, AABBInt area);

    /**
     * Called by View/Container classes -> probably no need to override
     *
     * @param event mouse event
     * @return if event propagation should be stopped
     */
    public boolean handleMouseUpdate(MouseEvent event) {
        if (event.getAction() == MouseEvent.EXIT) {
            this.setMouseHover(false);
        }
        if (event.getAction() == MouseEvent.ENTER) {
            this.setMouseHover(true);
        }
        if (event.getAction() == MouseEvent.CLICK && this.isMouseInBounds(event.getX(), event.getY())) {
            KeyEventManager.setFocusedElement(this);
        }
        if(this.isInteractive()){
            this.mouseEvent(event);
        }
        return this.preventMouseEventPropagate(event);
    }

    /**
     * override this method to change default behavior (look into container class for example)
     *
     * @param event mouse event
     * @return if event propagation should be stopped
     */
    protected boolean preventMouseEventPropagate(MouseEvent event) {
        return true;
    }

    /**
     * Override this method to handle mouse events of element/container
     *
     * @param event mouse event
     */
    protected void mouseEvent(MouseEvent event) {
    }

    /**
     * Modifies original mouse event and sends exit event to last used element
     *
     * @param event mouse event
     * @return Customized mouse event
     */
    public boolean receiveChildMouseEvent(MouseEvent event, AbstractTreeElement parent) {
        if (this.getMouseEventBounds() == null) {
            return false;
        }
        boolean inBound = this.isMouseInBounds(event.getX(), event.getY());
        if (!inBound && !this.isMouseHover()) {
            return false;
        } //event not related
        ModifiableMouseEvent e = new ModifiableMouseEvent(event);
        if (!inBound && this.isMouseHover()) {
            e.setAction(MouseEvent.EXIT);
        }
        if (inBound && !this.isMouseHover()) {
            e.setAction(MouseEvent.ENTER);
            this.sendExitEventToLastElement(event, parent.getLastHoverElement());
            parent.setLastHoverElement(this);
        }
        if (lastEvent != e.getAction()) {
            lastEvent = e.getAction();
            //System.out.println(this+" "+e);
        }
        return this.handleMouseUpdate(e);
    }

    /**
     * Send Exit Mouse event to element that was last used
     *
     * @param event current mouse event
     */
    protected void sendExitEventToLastElement(MouseEvent event, Element lastElement) {
        if (lastElement != null) {
            ModifiableMouseEvent exiting = new ModifiableMouseEvent(event);
            exiting.setAction(MouseEvent.EXIT);
            lastElement.handleMouseUpdate(exiting);
        }
    }


    public KeyEventManager getKeyEventManager() {
        return keyEventManager;
    }

    public boolean handleKeyUpdate(KeyEvent event) {
        return this.getKeyEventManager().handleKeyEvent(event);
    }


    /**
     * Add new receiver for events (like checkbox change, etc)
     * @param receiverElement Element event receiver (probably mostly using inline abstract object creation)
     * @return this
     */
    public Element addElementEventReceiver(AbstractEventReceiverElement receiverElement){
        this.eventReceiverElements.add(receiverElement);
        return this;
    }

    /**
     * With filtering by Emitter class type
     * @param filter Class type filter (must extend Element)
     * @param receiverElement probably want to use inline definition
     * @return self
     */
    public Element addElementEventReceiver(Class<? extends Element> filter, AbstractEventReceiverElement receiverElement){
        receiverElement.setEmitterFilter(filter);
        return this.addElementEventReceiver(receiverElement);
    }

    /**
     * With filtering by Event type
     * @param typeFilter Event type (enum extending IElementEventType)
     * @param receiverElement probably want to use inline definition
     * @return self
     */
    public Element addElementEventReceiver(IElementEventType typeFilter, AbstractEventReceiverElement receiverElement){
        receiverElement.setTypeFilter(typeFilter);
        return this.addElementEventReceiver(receiverElement);
    }

    /**
     * With filtering on both Event Emitter class and Event type (see simpler overriding methods)
     * @param classFilter Class type filter (must extend Element)
     * @param typeFilter typeFilter Event type (enum extending IElementEventType)
     * @param receiverElement  probably want to use inline definition
     * @return self
     */
    public Element addElementEventReceiver(Class<? extends Element> classFilter, IElementEventType typeFilter, AbstractEventReceiverElement receiverElement){
        receiverElement.setEmitterFilter(classFilter);
        receiverElement.setTypeFilter(typeFilter);
        return this.addElementEventReceiver(receiverElement);
    }

    /**
     * Dummy method for receiving events -> Override if required
     * @param event Element event
     * @return if event propagation should be stopped
     */
    public boolean receiveElementEvent(ElementEvent event){
        for (AbstractEventReceiverElement eventReceiver : this.eventReceiverElements) {
            if(eventReceiver.filterEmitter(event.getEmitter()) && eventReceiver.filterType(event.getID())){
                return eventReceiver.receive(event);
            }
        }
        return false;
    }

    public Element getById(String id) {
        if(this.getId().equals(id)){
            return this;
        }
        return null;
    }

    public ArrayList<Element> getByAttribute(String name, String value){
        if(this.hasAttribute(name, value)){
            ArrayList<Element> r = new ArrayList<>();
            r.add(this);
            return r;
        }
        return null;
    }

    @Override
    public String toString() {
        String id = this.getId();
        if (id == null || id.length() == 0) {
            id = String.valueOf(this.hashCode());
        }
        return "Element{" +
                "id='" + id + "\' " +
                "type='" + this.getClass().getName() + "'" +
                '}';
    }

    public Element clone(){
        try {
            Element c = (Element) super.clone();
            if(c.getId().length() > 0){
                Pattern pattern = Pattern.compile(".*_(\\d+)$");
                Matcher matcher = pattern.matcher(c.getId());
                String newId = c.getId()+"_1";
                if(matcher.find()){
                    String id = matcher.group(matcher.groupCount()-1);
                    newId = c.getId().substring(0, id.length())+(Integer.parseInt(id)+1);
                }
                c.setId(newId);
            }
            return c;
        } catch (CloneNotSupportedException e) {
            // Element (and AbstractTreeElement) don't implement Cloneable yet
            throw new UnsupportedOperationException("Cloning GUI elements is not supported yet", e);
        }
    }

    /**
     * Called when element is added to some parent container
     */
    public void onAddedToParent(Container parent){}
}
