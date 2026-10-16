package pl.siarko.sketch.uiLib.element.virtual;

import java.util.HashMap;

public class RadioGroupManager {

    private static RadioGroupManager instance = null;

    public static RadioGroupManager getInstance(){
        if(instance == null){
            instance = new RadioGroupManager();
        }
        return instance;
    }

    private HashMap<String, RadioGroup> radioGroups = new HashMap<>();

    public RadioGroup getGroup(String name){
        if(!this.radioGroups.containsKey(name)){
            this.radioGroups.put(name, new RadioGroup(name));
        }
        return this.radioGroups.get(name);
    }

}
