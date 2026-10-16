package pl.siarko.sketch.uiLib.serialization.xmlConverters.propertyParser;

public interface IPropertyFieldParser {

    String parseField(String methodName, int argNum, String value);
}
