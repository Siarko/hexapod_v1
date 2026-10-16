package pl.siarko.sketch.uiLib.serialization.xmlConverters;

import com.thoughtworks.xstream.converters.Converter;
import com.thoughtworks.xstream.converters.MarshallingContext;
import com.thoughtworks.xstream.converters.UnmarshallingContext;
import com.thoughtworks.xstream.io.HierarchicalStreamReader;
import com.thoughtworks.xstream.io.HierarchicalStreamWriter;
import pl.siarko.sketch.uiLib.view.View;

import java.util.ArrayDeque;

public class GuiViewConverter implements Converter {
    @Override
    public void marshal(Object source, HierarchicalStreamWriter writer, MarshallingContext context) {

    }

    @Override
    public Object unmarshal(HierarchicalStreamReader reader, UnmarshallingContext context) {
        ArrayDeque<View> views = new ArrayDeque<>();
        while(reader.hasMoreChildren()){
            reader.moveDown();
            views.add((View) context.convertAnother(views, View.class));
            reader.moveUp();
        }
        return views;
    }

    @Override
    public boolean canConvert(Class type) {
        return type.equals(ArrayDeque.class);
    }
}
