package pl.siarko.sketch.uiLib.serialization;

import com.thoughtworks.xstream.XStream;
import pl.siarko.sketch.uiLib.GUI;
import pl.siarko.sketch.uiLib.container.Container;
import pl.siarko.sketch.uiLib.container.FillContainer;
import pl.siarko.sketch.uiLib.container.FlatContainer;
import pl.siarko.sketch.uiLib.container.GridContainer;
import pl.siarko.sketch.uiLib.element.DropdownList;
import pl.siarko.sketch.uiLib.element.Element;
import pl.siarko.sketch.uiLib.element.Input;
import pl.siarko.sketch.uiLib.serialization.xmlConverters.GuiGfxConverter;
import pl.siarko.sketch.uiLib.serialization.xmlConverters.element.InputValidatorConverter;
import pl.siarko.sketch.uiLib.style.TextAlign;
import pl.siarko.sketch.uiLib.style.container.StyleContainer;
import pl.siarko.sketch.uiLib.serialization.xmlConverters.BoundsConverter;
import pl.siarko.sketch.uiLib.serialization.xmlConverters.GuiViewConverter;
import pl.siarko.sketch.uiLib.serialization.xmlConverters.StyleContainerConverter;
import pl.siarko.sketch.uiLib.serialization.xmlConverters.container.*;
import pl.siarko.sketch.uiLib.serialization.xmlConverters.element.DropdownListOptionsConverter;
import pl.siarko.sketch.uiLib.serialization.xmlConverters.element.ElementConverter;
import pl.siarko.sketch.uiLib.serialization.xmlConverters.propertyParser.TextAlignParser;
import pl.siarko.sketch.uiLib.view.View;
import pl.siarko.sketch.util.AABBUnit;

import java.util.ArrayDeque;

public class DefaultGuiSerializationHandler implements IGuiXmlSerialization {
    @Override
    public void handle(XStream xstream) {
        xstream.alias("gui", GUI.class);
        xstream.alias("views", ArrayDeque.class);
        //xstream.alias("gfx", HashMap.class);
        xstream.alias("view", View.class);
        xstream.alias("bounds", AABBUnit.class);
        xstream.alias("container", Container.class);
        xstream.alias("element", Element.class);
        xstream.alias("styles", StyleContainer.class);

        xstream.registerConverter(new GuiViewConverter());
        xstream.registerConverter(new BoundsConverter());
        xstream.registerConverter(new ElementConverter());
        xstream.registerConverter(new ContainerConverter());

        xstream.registerLocalConverter(GUI.class, "gfxClasses", new GuiGfxConverter());
        xstream.registerLocalConverter(FlatContainer.class, "direction", new DirectionConverter());
        xstream.registerLocalConverter(FlatContainer.class, "children", new FlatChildrenConverter());
        xstream.registerLocalConverter(FillContainer.class, "child", new FillChildConverter());
        xstream.registerLocalConverter(GridContainer.class, "children", new GridChildrenConverter());
        xstream.registerLocalConverter(DropdownList.class, "options", new DropdownListOptionsConverter());
        xstream.registerLocalConverter(Input.class, "validator", new InputValidatorConverter());

        StyleContainerConverter styleContainerConverter = new StyleContainerConverter();
        styleContainerConverter.addFieldParser(TextAlign.class, new TextAlignParser());
        xstream.registerLocalConverter(Element.class, "styles", styleContainerConverter);
    }
}
