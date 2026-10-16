package pl.siarko.sketch.uiLib.style.container;

import pl.siarko.sketch.uiLib.style.GfxStyle;

public interface IGetHandler {
    GfxStyle onGet(StyleContainer container, GfxStyle property, boolean isDefault);
}
