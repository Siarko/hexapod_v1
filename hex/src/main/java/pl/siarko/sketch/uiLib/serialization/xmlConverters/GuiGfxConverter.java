package pl.siarko.sketch.uiLib.serialization.xmlConverters;

import com.thoughtworks.xstream.converters.Converter;
import com.thoughtworks.xstream.converters.MarshallingContext;
import com.thoughtworks.xstream.converters.UnmarshallingContext;
import com.thoughtworks.xstream.io.HierarchicalStreamReader;
import com.thoughtworks.xstream.io.HierarchicalStreamWriter;
import pl.siarko.sketch.uiLib.style.GfxClass;
import pl.siarko.sketch.uiLib.style.container.StyleContainer;

import java.util.HashMap;

public class GuiGfxConverter implements Converter {
    @Override
    public void marshal(Object source, HierarchicalStreamWriter writer, MarshallingContext context) {

    }

    @Override
    public Object unmarshal(HierarchicalStreamReader reader, UnmarshallingContext context) {
        HashMap<String, GfxClass> result = new HashMap<>();
        StyleContainerConverter styleContainerConverter = new StyleContainerConverter();
        while(reader.hasMoreChildren()){
            reader.moveDown();
            String name = reader.getAttribute("name");
            GfxClass gfxClass = new GfxClass();
            gfxClass.setName(name);
            StyleContainer styleContainer = (StyleContainer) styleContainerConverter.unmarshal(reader, context);
            gfxClass.setStyleContainer(styleContainer);
            result.put(name, gfxClass);
            reader.moveUp();
        }
        return result;
    }

    @Override
    public boolean canConvert(Class type) {
        return type.equals(HashMap.class);
    }
}
