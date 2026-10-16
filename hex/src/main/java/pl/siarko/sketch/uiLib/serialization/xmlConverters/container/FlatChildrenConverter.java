package pl.siarko.sketch.uiLib.serialization.xmlConverters.container;

import com.thoughtworks.xstream.converters.Converter;
import com.thoughtworks.xstream.converters.MarshallingContext;
import com.thoughtworks.xstream.converters.UnmarshallingContext;
import com.thoughtworks.xstream.io.HierarchicalStreamReader;
import com.thoughtworks.xstream.io.HierarchicalStreamWriter;
import pl.siarko.sketch.uiLib.container.Container;
import pl.siarko.sketch.uiLib.element.Element;
import pl.siarko.sketch.util.unit.Unit;

import java.util.LinkedHashMap;

public class FlatChildrenConverter implements Converter {

    @Override
    public boolean canConvert(Class type) {
        return type.equals(LinkedHashMap.class);
    }

    @Override
    public void marshal(Object source, HierarchicalStreamWriter writer, MarshallingContext context) {

    }

    @Override
    public Object unmarshal(HierarchicalStreamReader reader, UnmarshallingContext context) {
        LinkedHashMap<Element, Unit> result = new LinkedHashMap<>();
        while(reader.hasMoreChildren()){
            reader.moveDown();
            Unit size = Unit.fromString(reader.getAttribute("size"));
            if(reader.hasMoreChildren()){
                reader.moveDown();
                boolean container = reader.getNodeName().equals("container");
                Element e;
                if(container){
                    e = (Container) context.convertAnother(result, Container.class);
                }else{
                    e = (Element) context.convertAnother(result, Element.class);
                }
                reader.moveUp();
                result.put(e, size);
            }
            reader.moveUp();
        }
        return result;
    }
}
