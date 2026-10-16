package pl.siarko.sketch.uiLib.element;

import pl.siarko.sketch.uiLib.io.event.IEventHandler;
import pl.siarko.sketch.uiLib.io.event.IOEvent;

public class DropdownListOption extends Button {

    private String value = null;

    private boolean isDefault = false;

    private DropdownList dropdownListParent = null;


    public DropdownListOption(String label, String value){
        this(label, value, null);
    }

    public DropdownListOption(String label, String value, IEventHandler handler) {
        this.value = value;
        this.setText(label);
        this.setOnClick(handler);
    }

    public String getValue() {
        return value;
    }

    public DropdownListOption setValue(String value) {
        this.value = value;
        return this;
    }

    public DropdownList getDropdownListParent() {
        return dropdownListParent;
    }

    public DropdownListOption setDropdownListParent(DropdownList dropdownListParent) {
        this.dropdownListParent = dropdownListParent;
        return this;
    }

    @Override
    protected void callClickHandler(IOEvent event) {
        if(this.getDropdownListParent() != null){
            this.getDropdownListParent().onOptionSelected(event);
        }
        super.callClickHandler(event);
    }

    public boolean isDefault() {
        return isDefault;
    }

    public DropdownListOption setDefault(boolean aDefault) {
        isDefault = aDefault;
        return this;
    }
}
