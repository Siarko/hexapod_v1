package pl.siarko.sketch.uiLib.serialization.xmlConverters.element;

import com.thoughtworks.xstream.converters.Converter;
import com.thoughtworks.xstream.converters.MarshallingContext;
import com.thoughtworks.xstream.converters.UnmarshallingContext;
import com.thoughtworks.xstream.io.HierarchicalStreamReader;
import com.thoughtworks.xstream.io.HierarchicalStreamWriter;
import pl.siarko.sketch.uiLib.element.DropdownListOption;

import java.util.ArrayDeque;

public class DropdownListOptionsConverter implements Converter {
    @Override
    public void marshal(Object source, HierarchicalStreamWriter writer, MarshallingContext context) {

    }

    @Override
    public Object unmarshal(HierarchicalStreamReader reader, UnmarshallingContext context) {
        ArrayDeque<DropdownListOption> result = new ArrayDeque<>();
        while(reader.hasMoreChildren()){
            reader.moveDown();
            String value = reader.getAttribute("value");
            String id = reader.getAttribute("id");
            String def = reader.getAttribute("default");
            if(value != null){
                DropdownListOption option = new DropdownListOption(reader.getValue(), value);
                option.setId(id);
                if(def != null && (def.equals("true") || def.equals("1"))){
                    option.setDefault(true);
                }
                result.add(option);
            }
            reader.moveUp();
        }
        return result;
    }

    @Override
    public boolean canConvert(Class type) {
        return type.equals(ArrayDeque.class);
    }
}
