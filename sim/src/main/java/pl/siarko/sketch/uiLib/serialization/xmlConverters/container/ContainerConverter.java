package pl.siarko.sketch.uiLib.serialization.xmlConverters.container;

import com.thoughtworks.xstream.converters.ConversionException;
import com.thoughtworks.xstream.converters.Converter;
import com.thoughtworks.xstream.converters.MarshallingContext;
import com.thoughtworks.xstream.converters.UnmarshallingContext;
import com.thoughtworks.xstream.io.HierarchicalStreamReader;
import com.thoughtworks.xstream.io.HierarchicalStreamWriter;
import pl.siarko.sketch.uiLib.GUI;
import pl.siarko.sketch.uiLib.container.Container;
import pl.siarko.sketch.uiLib.style.container.StyleContainer;

public class ContainerConverter implements Converter {
    @Override
    public void marshal(Object source, HierarchicalStreamWriter writer, MarshallingContext context) {

    }

    @Override
    public Object unmarshal(HierarchicalStreamReader reader, UnmarshallingContext context) {
        String type = GUI.CLASS_PATH+"container."+reader.getAttribute("type");
        Container container = null;
        try {
            Class<?> clazz = Class.forName(type);
            container = (Container) clazz.getConstructor().newInstance();
            StyleContainer styleContainer = container.getStyleContainer();
            container = (Container) context.convertAnother(container, clazz);
            container.getStyleContainer().mergeStyleContainer(styleContainer);
        } catch (Exception e) {
            throw new ConversionException("Could not create GUI container of type " + type, e);
        }
        return container;
    }

    @Override
    public boolean canConvert(Class type) {
        return type.equals(Container.class);
    }
}
