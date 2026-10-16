package pl.siarko.sketch.uiLib.serialization.xmlConverters.container;

import com.thoughtworks.xstream.converters.Converter;
import com.thoughtworks.xstream.converters.MarshallingContext;
import com.thoughtworks.xstream.converters.UnmarshallingContext;
import com.thoughtworks.xstream.io.HierarchicalStreamReader;
import com.thoughtworks.xstream.io.HierarchicalStreamWriter;
import pl.siarko.sketch.uiLib.element.Element;

public class FillChildConverter implements Converter {


    @Override
    public boolean canConvert(Class type) {
        return type.equals(Element.class);
    }

    @Override
    public void marshal(Object source, HierarchicalStreamWriter writer, MarshallingContext context) {

    }

    @Override
    public Object unmarshal(HierarchicalStreamReader reader, UnmarshallingContext context) {
        reader.moveDown();
        Element e = null;
        e = (Element) context.convertAnother(e, Element.class);
        reader.moveUp();
        return e;
    }
}
