package pl.siarko.sketch.uiLib.serialization.xmlConverters;

import com.thoughtworks.xstream.converters.ConversionException;
import com.thoughtworks.xstream.converters.Converter;
import com.thoughtworks.xstream.converters.MarshallingContext;
import com.thoughtworks.xstream.converters.UnmarshallingContext;
import com.thoughtworks.xstream.io.HierarchicalStreamReader;
import com.thoughtworks.xstream.io.HierarchicalStreamWriter;
import pl.siarko.sketch.uiLib.GUI;
import pl.siarko.sketch.uiLib.style.GfxStyle;
import pl.siarko.sketch.uiLib.style.TextAlign;
import pl.siarko.sketch.uiLib.style.container.StyleContainer;
import pl.siarko.sketch.uiLib.serialization.xmlConverters.propertyParser.IPropertyFieldParser;
import pl.siarko.sketch.util.Reflection;

import java.util.HashMap;

public class StyleContainerConverter implements Converter {

    private Reflection reflectionHelper = new Reflection();

    @Override
    public void marshal(Object source, HierarchicalStreamWriter writer, MarshallingContext context) {

    }

    @Override
    public Object unmarshal(HierarchicalStreamReader reader, UnmarshallingContext context) {
        StyleContainer container = new StyleContainer();

        String parentClasses = reader.getAttribute("use");
        if(parentClasses != null && parentClasses.length() > 0){
            for (String cName : parentClasses.split(" ")) {
                container.addParentStyleClassName(cName.trim());
            }
        }

        while(reader.hasMoreChildren()){
            reader.moveDown();
            GfxStyle property = this.createStyle(reader);
            if(property != null){
                container.set(property);
            }
            reader.moveUp();
        }
        return container;
    }

    private GfxStyle createStyle(HierarchicalStreamReader reader) {
        GfxStyle style = null;
        String[] nameParts = reader.getNodeName().split(":");
        String styleType = nameParts[0];
        HashMap<String, String> attributes = new HashMap<>();
        for (int i = 0; i < reader.getAttributeCount(); i++){
            String attrName = reader.getAttributeName(i);
            //uppercase first letter of attribute name
            attrName = attrName.substring(0, 1).toUpperCase() + attrName.substring(1);
            attributes.put("set"+attrName, reader.getAttribute(i));
        }
        String value = reader.getValue().trim();
        if(value.length() > 0){
            attributes.put("set", value);
        }

        String packageName = GUI.CLASS_PATH+"style."+styleType;
        try {
            Class<GfxStyle> type = (Class<GfxStyle>) Class.forName(packageName);
            style = type.getConstructor().newInstance();
            reflectionHelper.callMethods(style, attributes);
            //style modifiers
            for(int i = 1; i < nameParts.length; i++){
                style.addModifier(nameParts[i]);
            }
        }
        catch (ClassNotFoundException e){
            // Unknown style tag - skip it, the rest of the GUI can still load
            System.err.println("Unable to load GfxStyle child class for "+styleType+" : "+value);
        }
        catch (Exception e) {
            throw new ConversionException("Could not create GUI style " + styleType, e);
        }

        return style;
    }



    @Override
    public boolean canConvert(Class type) {
        return type.equals(StyleContainer.class);
    }

    public void addFieldParser(Class<TextAlign> textAlignClass, IPropertyFieldParser propertyFieldParser) {
        this.reflectionHelper.addFieldParser(textAlignClass, propertyFieldParser);
    }

}
