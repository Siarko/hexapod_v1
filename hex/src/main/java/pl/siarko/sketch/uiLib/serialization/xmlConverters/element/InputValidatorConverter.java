package pl.siarko.sketch.uiLib.serialization.xmlConverters.element;

import com.thoughtworks.xstream.converters.Converter;
import com.thoughtworks.xstream.converters.MarshallingContext;
import com.thoughtworks.xstream.converters.UnmarshallingContext;
import com.thoughtworks.xstream.io.HierarchicalStreamReader;
import com.thoughtworks.xstream.io.HierarchicalStreamWriter;
import pl.siarko.sketch.uiLib.element.validation.IInputValidator;
import pl.siarko.sketch.uiLib.element.validation.PregMatchValidator;

public class InputValidatorConverter implements Converter {
    @Override
    public void marshal(Object source, HierarchicalStreamWriter writer, MarshallingContext context) {

    }

    @Override
    public Object unmarshal(HierarchicalStreamReader reader, UnmarshallingContext context) {
        PregMatchValidator validator = new PregMatchValidator();
        validator.setRegex(reader.getValue());
        return validator;
    }

    @Override
    public boolean canConvert(Class type) {
        return type.isAssignableFrom(IInputValidator.class);
    }
}
