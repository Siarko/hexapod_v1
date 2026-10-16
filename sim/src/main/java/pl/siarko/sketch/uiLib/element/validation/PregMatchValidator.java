package pl.siarko.sketch.uiLib.element.validation;

public class PregMatchValidator implements IInputValidator {

    private String regex = ".*";

    public String getRegex() {
        return regex;
    }

    public PregMatchValidator setRegex(String regex) {
        this.regex = regex;
        return this;
    }

    @Override
    public boolean validate(String value, String newChars) {
        return (value+newChars).matches(this.getRegex());
    }
}
