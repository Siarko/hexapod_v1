package pl.siarko.sketch.uiLib.serialization.xmlConverters.container;

import com.thoughtworks.xstream.converters.Converter;
import com.thoughtworks.xstream.converters.MarshallingContext;
import com.thoughtworks.xstream.converters.UnmarshallingContext;
import com.thoughtworks.xstream.io.HierarchicalStreamReader;
import com.thoughtworks.xstream.io.HierarchicalStreamWriter;
import pl.siarko.sketch.uiLib.container.Container;
import pl.siarko.sketch.uiLib.element.Element;

import java.util.HashMap;

public class GridChildrenConverter implements Converter {
    @Override
    public void marshal(Object source, HierarchicalStreamWriter writer, MarshallingContext context) {

    }

    @Override
    public Object unmarshal(HierarchicalStreamReader reader, UnmarshallingContext context) {
        HashMap<Integer, HashMap<Integer, Element>> result = new HashMap<>();
        int x = 0, y = 0;
        //children
        while(reader.hasMoreChildren()){
            reader.moveDown();
            //row
            HashMap<Integer, Element> row = new HashMap<>();
            while(reader.hasMoreChildren()){
                reader.moveDown();
                //col
                if(reader.hasMoreChildren()){
                    reader.moveDown();
                    Element element = null;
                    if(reader.getNodeName().equals("container")){
                        element = (Element) context.convertAnother(element, Container.class);
                    }else{
                        element = (Element) context.convertAnother(element, Element.class);
                    }
                    row.put(x, element);
                    reader.moveUp();
                }
                reader.moveUp();
                x++;
            }
            result.put(y, row);
            reader.moveUp();
            x = 0;
            y++;
        }
        return result;
    }

    @Override
    public boolean canConvert(Class type) {
        return type.equals(HashMap.class);
    }
}
