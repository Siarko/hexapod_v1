package pl.siarko.sketch.uiLib.serialization.xmlConverters.propertyParser;

import processing.core.PConstants;

public class TextAlignParser implements IPropertyFieldParser {

    @Override
    public String parseField(String methodName, int argNum, String value) {
        if(methodName.equals("setHorizontal") || methodName.equals("setVertical")){
            if(value.equals("left")){value = PConstants.LEFT+""; }
            if(value.equals("center")){value = PConstants.CENTER+"";}
            if(value.equals("right")){value = PConstants.RIGHT+"";}
            if(value.equals("top")){value = PConstants.TOP+"";}
            if(value.equals("bottom")){value = PConstants.BOTTOM+"";}
        }
        return value;
    }
}
