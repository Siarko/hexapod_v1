package pl.siarko.sketch.uiLib.style.container;

import pl.siarko.sketch.uiLib.style.GfxStyle;

public interface ISetHandler {
    <T extends GfxStyle> T onSet(StyleContainer container, T property);
}
