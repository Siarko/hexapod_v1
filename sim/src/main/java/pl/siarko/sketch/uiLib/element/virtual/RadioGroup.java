package pl.siarko.sketch.uiLib.element.virtual;

import pl.siarko.sketch.uiLib.element.Radio;

import java.util.ArrayDeque;

public class RadioGroup {

    private String name;

    private ArrayDeque<Radio> radios = new ArrayDeque<>();
    private ArrayDeque<IRadioChangeHandler> radioChangeHandlers = new ArrayDeque<>();


    public RadioGroup(String name) {
        this.name = name;
    }

    public String getName() {
        return name;
    }

    public RadioGroup setName(String name) {
        this.name = name;
        return this;
    }

    public void connect(Radio radio) {
        if(!this.radios.contains(radio)){
            this.radios.add(radio);
        }
    }

    public ArrayDeque<Radio> getAll(){
        return this.radios;
    }

    public void dispatchChange(String selectedId){
        for (IRadioChangeHandler handler: this.radioChangeHandlers) {
            handler.onRadioChange(selectedId);
        }
    }

    public void addOnChange(IRadioChangeHandler handler) {
        this.radioChangeHandlers.add(handler);
    }
}
