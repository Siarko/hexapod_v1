package pl.siarko.sketch.uiLib.serialization.xmlConverters.element;

import com.thoughtworks.xstream.converters.ConversionException;
import com.thoughtworks.xstream.converters.Converter;
import com.thoughtworks.xstream.converters.MarshallingContext;
import com.thoughtworks.xstream.converters.UnmarshallingContext;
import com.thoughtworks.xstream.io.HierarchicalStreamReader;
import com.thoughtworks.xstream.io.HierarchicalStreamWriter;
import pl.siarko.sketch.uiLib.GUI;
import pl.siarko.sketch.uiLib.element.Element;
import pl.siarko.sketch.uiLib.style.container.StyleContainer;
import pl.siarko.sketch.util.Reflection;

public class ElementConverter implements Converter {

    private Reflection reflectionHelper = new Reflection();

    @Override
    public void marshal(Object source, HierarchicalStreamWriter writer, MarshallingContext context) {

    }

    @Override
    public Object unmarshal(HierarchicalStreamReader reader, UnmarshallingContext context) {
        String typeName = GUI.CLASS_PATH+"element."+reader.getAttribute("type");
        String id = reader.getAttribute("id");
        Element element = null;
        try {
            Class<?> clazz = Class.forName(typeName);
            element = (Element) clazz.getConstructor().newInstance();
            StyleContainer container = element.getStyleContainer();
            element = (Element) context.convertAnother(element, clazz);
            String value = reader.getValue().trim();
            if(id != null){
                element.setId(id);
            }
            element.getStyleContainer().setElement(element).mergeStyleContainer(container);
            if(value.length() > 0){
                this.reflectionHelper.callMethod(element, "set", value);
            }
        } catch (Exception e) {
            throw new ConversionException("Could not create GUI element of type " + typeName
                    + (id != null ? " (id=" + id + ")" : ""), e);
        }
        return element;
    }

    @Override
    public boolean canConvert(Class type) {
        return type.equals(Element.class);
    }
}
