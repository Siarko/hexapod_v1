package pl.siarko.sketch.uiLib;

import com.thoughtworks.xstream.XStream;
import com.thoughtworks.xstream.annotations.XStreamAlias;
import com.thoughtworks.xstream.converters.reflection.PureJavaReflectionProvider;
import pl.siarko.sketch.io.handlers.IKeyEventHandler;
import pl.siarko.sketch.io.handlers.IMouseEventHandler;
import pl.siarko.sketch.uiLib.element.Element;
import pl.siarko.sketch.uiLib.io.event.ModifiableMouseEvent;
import pl.siarko.sketch.uiLib.style.GfxClass;
import pl.siarko.sketch.uiLib.serialization.DefaultGuiSerializationHandler;
import pl.siarko.sketch.uiLib.serialization.IGuiXmlSerialization;
import pl.siarko.sketch.uiLib.view.View;
import pl.siarko.sketch.util.AABBInt;
import processing.core.PApplet;
import processing.event.KeyEvent;
import processing.event.MouseEvent;

import java.net.URL;
import java.util.ArrayDeque;
import java.util.HashMap;

public class GUI implements IMouseEventHandler, IKeyEventHandler {

    private PApplet sketch;
    private static GUI instance = null;
    public static String CLASS_PATH = null;
    private ArrayDeque<View> views = new ArrayDeque<>();
    private final pl.siarko.sketch.uiLib.view.TooltipRenderer tooltips = new pl.siarko.sketch.uiLib.view.TooltipRenderer();
    private DebugOverlay debugOverlay = new DebugOverlay();

    @XStreamAlias("gfx")
    protected HashMap<String, GfxClass> gfxClasses = new HashMap<>();

    private static final ArrayDeque<IGuiXmlSerialization> xmlSerializationHandlers = new ArrayDeque<>();

    private GUI(){
        GUI.addXmlSerializationHandler(new DefaultGuiSerializationHandler());
    }

    public static GUI getInstance(){
        if(GUI.instance == null){
            GUI.CLASS_PATH = createClassPath();
            GUI.instance = new GUI();
        }
        return GUI.instance;
    }

    public static GUI getInstance(PApplet sketch){
        GUI.getInstance().sketch = sketch;
        return GUI.getInstance();
    }

    private static String createClassPath(){
        String path = GUI.class.getName();
        return path.substring(0, path.length()-GUI.class.getSimpleName().length());
    }

    public DebugOverlay getDebugOverlay(){
        return this.debugOverlay;
    }

    public boolean hasGfxClass(String name){
        return this.gfxClasses.containsKey(name);
    }

    public GfxClass getGfxClass(String name){
        return this.gfxClasses.get(name);
    }

    public void draw(){
        //GUI
        sketch.push();
        sketch.hint(PApplet.DISABLE_DEPTH_TEST);
        sketch.camera();
        sketch.noLights();

        //draw current views
        for (View v : views) {
            if(v.isActive()){
                v.draw(sketch, this.getScreenAABB(sketch));
            }
        }
        this.tooltips.draw(sketch, views);
        this.debugOverlay.draw(sketch);
        sketch.lights();
        sketch.hint(PApplet.ENABLE_DEPTH_TEST);
        sketch.pop();
    }

    /** The views, for tools walking the whole element tree (the simulator's control port) - do not modify */
    public Iterable<View> getViews(){
        return views;
    }

    public void addView(View view){
        this.views.add(view);
        view.setContainer(view.getContainer());
    }

    public PApplet getSketch() {
        return this.sketch;
    }

    protected AABBInt getScreenAABB(PApplet sketch){
        return new AABBInt(0,0, sketch.width,sketch.height);
    }

    /**
     * @return is mouse in any of active views
     */
    public boolean isUsingMouse() {
        for (View v : views) {
            if(v.isActive() && v.isMouseInAABB(this.getScreenAABB(sketch), sketch.mouseX, sketch.mouseY)){
                return true;
            }
        }
        return false;
    }

    /**
     * Called by PApplet class; passes event to views -> container -> children
     * @param event
     */
    public boolean mouseEvent(MouseEvent event){
        // first an open dropdown's list: drawn on top, it may reach out of its view (the replay panel's From robot)
        for (View v : views) {
            if(v.isActive() && v.sendTopMouseEvent(event)){
                return true;
            }
        }
        for (View v : views) {
            if(v.isActive()){
                ModifiableMouseEvent modifiableEvent = new ModifiableMouseEvent(event);
                if(!v.isMouseInAABB(this.getScreenAABB(sketch), event.getX(), event.getY())){
                    if(v.isMouseHover()){
                        modifiableEvent.setAction(MouseEvent.EXIT);
                        v.handleMouseUpdate(modifiableEvent);
                    }
                    v.setMouseHover(false);
                    continue;
                }else{
                    if(!v.isMouseHover()){
                        modifiableEvent.setAction(MouseEvent.ENTER);
                        v.handleMouseUpdate(modifiableEvent);
                    }
                    v.setMouseHover(true);
                }
                if(v.handleMouseUpdate(event)){
                    return true;
                }
            }
        }
        return false;
    }
    /**
     * Called by PApplet class;
     * Calls global listeners and
     * passes event to views -> container -> children
     * @param event
     */
    public boolean keyEvent(KeyEvent event){
        for (View v : views) {
            if(v.isActive() && v.handleKeyUpdate(event)){
                return true;
            }
        }
        return false;
    }

    public Element getById(String id){
        Element element;
        for (View view : this.views) {
            element = view.getById(id);
            if(element != null){
                return element;
            }
        }
        return null;
    }

    public <T> T getById(Class<T> clazz, String id){
        Element element;
        for (View view : this.views) {
            element = view.getById(id);
            if(element != null && clazz.isAssignableFrom(element.getClass())){
                return (T) element;
            }
        }
        return null;
    }

    /**
     * Add custom xml serialization handler -> Look at DefaultGuiSerializationHandler
     * @param handler
     */
    public static void addXmlSerializationHandler(IGuiXmlSerialization handler){
        GUI.xmlSerializationHandlers.add(handler);
    }

    private static GUI loadGuiFromUrl(PApplet sketch, URL xmlUrl){
        if(xmlUrl == null){
            throw new IllegalArgumentException("GUI xml file not found");
        }
        XStream xstream = new XStream(new PureJavaReflectionProvider());
        xstream.allowTypesByWildcard(new String[]{"pl.siarko.**"});
        xstream.processAnnotations(View.class);
        xstream.processAnnotations(GUI.class);
        for (IGuiXmlSerialization handler : GUI.xmlSerializationHandlers) {
            handler.handle(xstream);
        }
        GUI gui = (GUI) xstream.fromXML(xmlUrl);
        for (View v : gui.views) {
            v.setContainer(v.getContainer());
        }
        return gui;
    }

    public static GUI loadFromUrl(PApplet sketch, URL xmlUrl){
        GUI gui = GUI.getInstance(sketch);
        gui.loadFromUrl(xmlUrl);
        return gui;
    }

    public void loadFromUrl(URL xmlUrl){
        GUI gui = GUI.loadGuiFromUrl(this.sketch, xmlUrl);
        this.views = gui.views;
        this.gfxClasses = gui.gfxClasses;
    }

}
