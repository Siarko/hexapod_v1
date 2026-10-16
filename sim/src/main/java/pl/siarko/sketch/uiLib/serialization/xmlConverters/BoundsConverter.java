package pl.siarko.sketch.uiLib.serialization.xmlConverters;

import com.thoughtworks.xstream.converters.Converter;
import com.thoughtworks.xstream.converters.MarshallingContext;
import com.thoughtworks.xstream.converters.UnmarshallingContext;
import com.thoughtworks.xstream.io.HierarchicalStreamReader;
import com.thoughtworks.xstream.io.HierarchicalStreamWriter;
import pl.siarko.sketch.util.AABBUnit;
import pl.siarko.sketch.util.unit.Percent;
import pl.siarko.sketch.util.unit.Pixel;
import pl.siarko.sketch.util.unit.Unit;

public class BoundsConverter implements Converter {
    @Override
    public void marshal(Object source, HierarchicalStreamWriter writer, MarshallingContext context) {

    }

    @Override
    public Object unmarshal(HierarchicalStreamReader reader, UnmarshallingContext context) {
        Unit x = new Pixel();
        Unit y = new Pixel();
        Unit w = new Percent(100);
        Unit h = new Percent(100);
        for(int i =0; i < reader.getAttributeCount(); i++){
            String name = reader.getAttributeName(i);
            String value = reader.getAttribute(name);
            if(value.length() == 0){ continue; }
            if(name.equals("x")){
                x = Unit.fromString(value);
            }
            if(name.equals("y")){
                y = Unit.fromString(value);
            }
            if(name.equals("width")){
                w = Unit.fromString(value);
            }
            if(name.equals("height")){
                h = Unit.fromString(value);
            }
        }

        return new AABBUnit(x,y,w,h);
    }

    @Override
    public boolean canConvert(Class type) {
        return type.equals(AABBUnit.class);
    }
}
