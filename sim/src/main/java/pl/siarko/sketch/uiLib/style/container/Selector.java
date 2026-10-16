package pl.siarko.sketch.uiLib.style.container;

import pl.siarko.sketch.uiLib.style.GfxStyle;

import java.util.ArrayDeque;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.Map;

public class Selector {

    private ArrayDeque<Class<?>> typeSelector = new ArrayDeque<>();
    private boolean typeFiltering = false;

    private String flavour = null;
    private boolean flavourFiltering = true;

    private ArrayDeque<String> modifiers = new ArrayDeque<>();
    private boolean modifierFiltering = false;

    private boolean filterByIsDefault = false;
    private boolean byDefaultFiltering = false;

    public ArrayDeque<Class<?>> getTypeSelectors(){
        return this.typeSelector;
    }

    public Selector getByType(Class<?> ...typeSelector){
        this.typeSelector.clear();
        this.typeSelector.addAll(Arrays.asList(typeSelector));
        this.typeFiltering = true;
        return this;
    }
    public Selector dontGetByType(){
        this.typeSelector.clear();
        this.typeFiltering = false;
        return this;
    }

    public Selector getByFlavour(String flavour){
        this.flavour = flavour;
        this.flavourFiltering = true;
        return this;
    }
    public Selector getByFlavour(){
        this.flavour = null;
        this.flavourFiltering = true;
        return this;
    }
    public Selector dontGetByFlavour(){
        this.flavour = null;
        this.flavourFiltering = false;
        return this;
    }

    public Selector getByModifiers(ArrayDeque<String> modifiers){
        this.modifiers = new ArrayDeque<>(modifiers);
        this.modifierFiltering = true;
        return this;
    }
    public Selector getByModifier(String modifier){
        this.modifiers = new ArrayDeque<>();
        this.modifiers.add(modifier);
        this.modifierFiltering = true;
        return this;
    }
    public Selector getByModifiers(){
        this.modifiers.clear();
        this.modifierFiltering = true;
        return this;
    }
    public Selector dontGetByModifiers(){
        this.modifiers.clear();
        this.modifierFiltering = false;
        return this;
    }

    private boolean matchModifiers(ArrayDeque<String> mods) {
        if(this.modifiers.size() == 0 && mods.size() != 0){
            return false;
        }
        for (String mod : this.modifiers) {
            if(!mods.contains(mod)){
                return false;
            }
        }
        return true;
    }

    public Selector getByIsDefault(){
        this.byDefaultFiltering = true;
        return this;
    }
    public Selector dontGetByIsDefault(){
        this.byDefaultFiltering = true;
        return this;
    }
    public Selector defaultValue(boolean state){
        this.filterByIsDefault = state;
        return this;
    }

    private boolean test(StyleContainer.Style style){
        GfxStyle gfxStyle = style.getGfxStyle();
        if(this.typeFiltering && !this.typeSelector.contains(gfxStyle.getClass())){
            return false;
        }
        if(this.modifierFiltering && !this.matchModifiers(gfxStyle.getModifiers())){
            return false;
        }
        if(this.flavourFiltering){
            if(this.flavour == null && gfxStyle.getFlavour() != null || this.flavour != null && !this.flavour.equals(gfxStyle.getFlavour())){
                return false;
            }
        }
        if(this.byDefaultFiltering && style.isDefault() != this.filterByIsDefault){
            return false;
        }
        return true;
    }

    public LinkedHashMap<String, StyleContainer.Style> query(
            LinkedHashMap<String, StyleContainer.Style> properties
    ){
        LinkedHashMap<String, StyleContainer.Style> result = new LinkedHashMap<>();
        for (Map.Entry<String, StyleContainer.Style> entry : properties.entrySet()) {
            if(this.test(entry.getValue())){
                result.put(entry.getKey(), entry.getValue());
            }
        }
        return result;
    }
    public StyleContainer.Style queryOne(LinkedHashMap<String, StyleContainer.Style> properties){
        for (Map.Entry<String, StyleContainer.Style> entry : properties.entrySet()) {
            if(this.test(entry.getValue())){
                return entry.getValue();
            }
        }
        return null;
    }

}
