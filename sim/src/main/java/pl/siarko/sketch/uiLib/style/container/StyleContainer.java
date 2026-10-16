package pl.siarko.sketch.uiLib.style.container;

import pl.siarko.sketch.uiLib.GUI;
import pl.siarko.sketch.uiLib.element.Element;
import pl.siarko.sketch.uiLib.style.GfxStyle;

import java.util.ArrayDeque;
import java.util.LinkedHashMap;
import java.util.Map;

public class StyleContainer {

    private static final String DEFAULT_STYLE_CLASS = "@default";

    /**
     * Reference to current Element that styles are being applied to
     */
    private Element element = null;
    /**
     * All style classes
     */
    private LinkedHashMap<String, Style> styles = new LinkedHashMap<>();
    /**
     * Style class names - declared in use attribute of xml <styles use="..."></styles>, separator - space
     */
    protected ArrayDeque<String> parentStyleClassNames = new ArrayDeque<>();

    public StyleContainer(){
    }

    public StyleContainer(Element element){
        this();
        this.element = element;
    }

    public StyleContainer setElement(Element element) {
        this.element = element;
        return this;
    }

    public StyleContainer addParentStyleClassName(String name){
        if(!this.parentStyleClassNames.contains(name)){
            this.parentStyleClassNames.add(name);
        }
        return this;
    }

    public StyleContainer removeParentStyleClassName(String name){
        this.parentStyleClassNames.remove(name);
        return this;
    }

    public ArrayDeque<String> getParentStyleClassNames() {
        return parentStyleClassNames;
    }

    /**
     * Applies styles in layers
     * - Default styles
     * - Styles from classes in definition order (with modifiers e.g. element flags)
     * - styles from inside <styles></styles> element
     * @return all styles - also including inheried ones
     */
    public LinkedHashMap<String, Style> getAllStyles(){
        GUI gui = GUI.getInstance();
        StyleContainer result = new StyleContainer().set(
                this.getAll(new Selector().dontGetByFlavour().getByIsDefault().defaultValue(true))
        );
        result.mergeStyleContainer(this, true);

        if(gui.hasGfxClass(DEFAULT_STYLE_CLASS)){ //default class
            result.mergeStyleContainer(gui.getGfxClass(DEFAULT_STYLE_CLASS).getStyleContainer(), true);
        }
        String elementClassName = "@"+this.element.getClass().getSimpleName();
        if(gui.hasGfxClass(elementClassName)){ //Element class name style class
            result.mergeStyleContainer(gui.getGfxClass(elementClassName).getStyleContainer(), true);
        }
        for (String className : this.parentStyleClassNames) {
            String[] nameParts = className.split(":");
            String[] modifiers = new String[nameParts.length-1];
            String name = nameParts[0];
            if(!GUI.getInstance().hasGfxClass(name)){ continue; }
            if(nameParts.length > 1){
                if (modifiers.length - 1 >= 0){
                    System.arraycopy(nameParts, 1, modifiers, 0, modifiers.length);
                }
                if(!this.element.hasAllFlags(modifiers)){continue;}
            }
            result.mergeStyleContainer(gui.getGfxClass(name).getStyleContainer(), true);
        }
        result.merge(this.getAll(new Selector().dontGetByFlavour().getByIsDefault().defaultValue(false)), true);
        return result.styles;
    }

    /**
     * @param gfxStyle
     * @return GfxStyle of requested type (class:modifiers@flavour)
     * Creates new default Style if not exists
     */
    public GfxStyle getOne(GfxStyle gfxStyle){
        Style p;
        String index = gfxStyle.getID();
        if(this.has(index)){ p = this.styles.get(index); }else{
            p = createDefaultStyle(gfxStyle);
        }
        return p.getGfxStyle();
    }

    /**
     * @param selector
     * @return Returns all matching defined styles
     */
    public LinkedHashMap<String, Style> getAll(Selector selector){
        return selector.query(this.styles);
    }

    /**
     * @param selector
     * @return One matching Style (First found)
     */
    public GfxStyle getOne(Selector selector){
        Style s = selector.queryOne(this.styles);
        if(s == null){
            selector.dontGetByModifiers();
            s = selector.queryOne(this.styles);
            if(s == null){
                ArrayDeque<Class<?>> clazzes = selector.getTypeSelectors();
                if(clazzes.size() > 1){
                    return null;
                }
                s = createDefaultStyle(clazzes.getFirst());
            }
        }
        return s.getGfxStyle();
    }


    public boolean has(GfxStyle gfxStyle) {
        return this.has(gfxStyle.getID());
    }
    public boolean has(String index) {
        return styles.containsKey(index);
    }

    public StyleContainer set(GfxStyle gfxStyle){
        return this.set(gfxStyle, false);
    }
    public StyleContainer set(GfxStyle gfxStyle, boolean isDefault){
        Style prop = new Style(gfxStyle);
        prop.setDefault(isDefault);
        this.styles.put(gfxStyle.getID(), prop);
        return this;
    }
    public StyleContainer set(Style style){
        this.styles.put(style.getGfxStyle().getID(), style);
        return this;
    }
    public StyleContainer set(LinkedHashMap<String, Style> styles){
        this.styles = styles;
        return this;
    }

    public StyleContainer mergeStyleContainer(StyleContainer container){
        return this.mergeStyleContainer(container, false);
    }
    public StyleContainer mergeStyleContainer(StyleContainer container, boolean overwrite){
        return this.merge(container.styles, overwrite);
    }
    public StyleContainer merge(LinkedHashMap<String, Style> styles, boolean overwrite){
        for (Map.Entry<String, Style> entry: styles.entrySet()){
            if(overwrite || !this.has(entry.getValue().getGfxStyle())){
                this.set(entry.getValue());
            }
        }
        return this;
    }

    private Style createDefaultStyle(Class<?> type){
        GfxStyle gfxStyle;
        try {
            gfxStyle = (GfxStyle) type.getConstructor().newInstance();
        } catch (ReflectiveOperationException e) {
            throw new IllegalStateException("Could not create default style " + type.getName()
                    + " - GfxStyle classes need a public no-arg constructor", e);
        }
        return new Style(gfxStyle).setDefault(true);
    }
    private Style createDefaultStyle(GfxStyle template){
        GfxStyle gfxStyle = null;
        try {
            gfxStyle = template.getClass().getConstructor().newInstance();
            gfxStyle.setFlavour(template.getFlavour());
            gfxStyle.setModifiers(template.getModifiers());
        } catch (ReflectiveOperationException e) {
            throw new IllegalStateException("Could not create default style " + template.getClass().getName()
                    + " - GfxStyle classes need a public no-arg constructor", e);
        }
        Style p = new Style(gfxStyle);
        p.setDefault(true);
        return p;
    }

    /**
     * Apply all generic properties (without flavour)
     */
    public void applyBasic(){
        Selector selector = new Selector();
        selector.getByFlavour();
        LinkedHashMap<String, Style> styles = this.sort(selector.query(this.getAllStyles()));
        for (Map.Entry<String, Style> entry: styles.entrySet()) {
            GfxStyle gfxStyle = entry.getValue().getGfxStyle();
            if(gfxStyle != null && gfxStyle.autoApply()){
                gfxStyle.applyWrapper(GUI.getInstance().getSketch(), element);
            }
        }
    }
    /**
     * Apply all flavoured properties
     */
    public void apply(Selector selector){
        LinkedHashMap<String, Style> styles = this.sort(selector.query(this.getAllStyles()));
        for (Map.Entry<String, Style> entry: styles.entrySet()) {
            GfxStyle gfxStyle = entry.getValue().getGfxStyle();
            if(gfxStyle != null){
                gfxStyle.applyWrapper(GUI.getInstance().getSketch(), element);
            }
        }
    }

    private LinkedHashMap<String, Style> sort(){
        return this.sort(this.styles);
    }

    /**
     * Sorts map so that all styles wit modifiers are at the end
     * @param original map
     * @return Sorted Styles MAP
     */
    private LinkedHashMap<String, Style> sort(LinkedHashMap<String, Style> original){
        LinkedHashMap<String, Style> result = new LinkedHashMap<>();
        for (Map.Entry<String, Style> style : original.entrySet()) {
            GfxStyle gfxp = style.getValue().getGfxStyle();
            if(gfxp.getFlavour() == null && gfxp.getModifiers().size() == 0){
                result.put(style.getKey(), style.getValue());
            }
        }
        for (Map.Entry<String, Style> style : original.entrySet()) {
            GfxStyle gfxs = style.getValue().getGfxStyle();
            if(gfxs.getFlavour() != null || gfxs.getModifiers().size() != 0){
                result.put(style.getKey(), style.getValue());
            }
        }
        return result;
    }

    public class Style {

        private GfxStyle gfxStyle;
        private boolean defaultValue = false;

        public Style(GfxStyle gfxStyle){
            this.setGfxStyle(gfxStyle);
        }

        public Style setGfxStyle(GfxStyle gfxStyle){
            this.gfxStyle = gfxStyle;
            this.setDefault(gfxStyle == null);
            return this;
        }

        public GfxStyle getGfxStyle(){
            return this.gfxStyle;
        }

        public Style setDefault(boolean state){
            this.defaultValue = state;
            return this;
        }

        public boolean isDefault(){
            return defaultValue;
        }

    }
}
