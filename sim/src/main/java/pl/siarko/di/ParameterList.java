package pl.siarko.di;

import java.util.HashMap;
import java.util.Map;

public class ParameterList {

    private Map<String, Object> parameters = new HashMap<>();

    public ParameterList(){ }

    public ParameterList(Map<String, Object> parameters) {
        this.parameters = parameters;
    }

    public ParameterList set(String paramName, Object obj) {
        this.parameters.put(paramName, obj);
        return this;
    }

    public Object getForName(String paramName){
        return this.parameters.get(paramName);
    }

    /** The first parameter assignable to the type, null if none */
    public Object getForType(Class<?> type){
        for (Object value : this.parameters.values()) {
            if (type.isInstance(value)) {
                return value;
            }
        }
        return null;
    }
}
