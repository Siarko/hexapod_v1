package pl.siarko.sketch.uiLib.serialization.xmlConverters.container;

import com.thoughtworks.xstream.converters.SingleValueConverter;
import pl.siarko.sketch.uiLib.container.FlatContainer;

public class DirectionConverter implements SingleValueConverter {

    @Override
    public String toString(Object obj) {
        return null;
    }

    @Override
    public Object fromString(String str) {
        return (str.equals("vertical")? FlatContainer.VERTICAL:FlatContainer.HORIZONTAL);
    }

    @Override
    public boolean canConvert(Class type) {
        return type.equals(Integer.class);
    }
}
