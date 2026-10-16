package pl.siarko.sketch.uiLib.style;

import pl.siarko.sketch.uiLib.style.container.StyleContainer;

public class GfxClass {

    protected String name = null;

    protected StyleContainer styleContainer = null;

    public GfxClass setStyleContainer(StyleContainer container){
        this.styleContainer = container;
        return this;
    }

    public StyleContainer getStyleContainer(){
        return this.styleContainer;
    }

    public String getName() {
        return name;
    }

    public GfxClass setName(String name) {
        this.name = name;
        return this;
    }
}
