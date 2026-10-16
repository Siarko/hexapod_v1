package pl.siarko.sketch.uiLib.style;

import pl.siarko.sketch.uiLib.element.Element;
import processing.core.PApplet;

import java.util.ArrayDeque;

public abstract class GfxStyle {

    private ArrayDeque<String> modifiers = new ArrayDeque<>();

    private String flavour = null;

    protected abstract void apply(PApplet sketch, Element element);

    public void applyWrapper(PApplet sketch, Element element){
        if(this.shouldApply(element)){
            //System.out.println("Apply "+this+" to "+element);
            this.apply(sketch, element);
        }
    }

    protected boolean shouldApply(Element element){
        for (String modifier : this.getModifiers()) {
            if (!element.hasFlag(modifier)) {
                return false;
            }
        }
        return true;
    }

    public GfxStyle addModifier(String name){
        this.modifiers.add(name);
        return this;
    }

    public ArrayDeque<String> getModifiers(){
        return this.modifiers;
    }

    public boolean hasModifiers(){
        return this.modifiers.size() > 0;
    }

    public String getFlavour() {
        return flavour;
    }

    public GfxStyle setFlavour(String flavour) {
        this.flavour = flavour;
        return this;
    }

    public String getID(){
        String modString = "";
        for (String modifier : this.modifiers) {
            modString += ":"+modifier;
        }
        String id = this.getClass().getName()+modString;
        if(this.flavour != null && this.flavour.length() > 0){
            id += "@"+this.flavour;
        }
        return id;
    }

    public void setModifiers(ArrayDeque<String> modifiers) {
        this.modifiers = modifiers;
    }

    /**
     * @return if method should be auto applied as default property
     */
    public boolean autoApply(){
        return true;
    }

    @Override
    public String toString() {
        String name = this.getClass().getSimpleName();
        if(this.hasModifiers()){
            for (String modifier : this.modifiers) {
                name += ":" + modifier;
            }
        }
        if(this.getFlavour() != null){
            name += "@"+this.getFlavour();
        }
        return name;
    }
}
