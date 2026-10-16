package pl.siarko.sketch.util;

import pl.siarko.sketch.uiLib.style.TextAlign;
import pl.siarko.sketch.uiLib.serialization.xmlConverters.propertyParser.IPropertyFieldParser;

import java.lang.reflect.InvocationTargetException;
import java.lang.reflect.Method;
import java.util.HashMap;

public class Reflection {

    private HashMap<String, IPropertyFieldParser> fieldParsers = new HashMap<>();

    public void addFieldParser(Class<TextAlign> textAlignClass, IPropertyFieldParser propertyFieldParser) {
        this.fieldParsers.put(textAlignClass.getName(), propertyFieldParser);
    }

    protected String callFieldParser(Class<?> type, String fieldName, int argNum, String value){
        if(this.fieldParsers.containsKey(type.getName())){
            return this.fieldParsers.get(type.getName()).parseField(fieldName, argNum, value);
        }
        return value;
    }

    public void callMethod(Object object, String methodName, String value) throws Exception {
        HashMap<String, String> arg = new HashMap<>();
        arg.put(methodName, value);
        this.callMethods(object, arg);
    }

    public void callMethods(Object object, HashMap<String, String> _arguments) throws Exception {
        HashMap<String, String> arguments = new HashMap<>(_arguments);
        Class<?> type = object.getClass();
        for (Method method : type.getMethods()) {
            String methodName = method.getName();
            if(method.getParameterCount() > 0){
                if(!arguments.containsKey(methodName)){continue;}
                String[] splitArg = arguments.get(methodName).split(",");
                for(int i = 0; i < splitArg.length; i++){
                    splitArg[i] = this.callFieldParser(type, methodName, i, splitArg[i]);
                }
                if(method.getParameterCount() != splitArg.length){continue;}
                Reflection.invoke(object, method, splitArg);
                arguments.remove(methodName);
            }
        }
    }

    public static void invoke(Object object, Method method, String ...value) throws Exception {
        Class<?>[] pt = method.getParameterTypes();
        if(pt.length != value.length){
            throw new Exception("Method argument count != values");
        }
        Object[] params = new Object[pt.length];
        try {
            for (int i = 0; i < pt.length; i++) {
                Class<?> type = pt[i];
                String v = value[i].trim();
                if (type.getName().equals("int")) {
                    params[i] = Integer.parseInt(v);
                }
                if (type.getName().equals("float")) {
                    params[i] = Float.parseFloat(v);
                }
                if (type.getName().equals("double")) {
                    params[i] = Double.parseDouble(v);
                }
                if (type.getName().equals("boolean")) {
                    params[i] = Boolean.parseBoolean(v);
                }
                if (type.getName().equals("char")) {
                    params[i] = v.charAt(0);
                }
                if (type.getName().equals("byte")) {
                    params[i] = Byte.parseByte(v);
                }
                if (type.getName().equals("long")) {
                    params[i] = Long.parseLong(v);
                }
                if (type.getName().equals("short")) {
                    params[i] = Short.parseShort(v);
                }
                if (type.getName().equals(String.class.getName())) {
                    params[i] = v;
                }
            }
            method.invoke(object, params);
        }catch (InvocationTargetException e){
            // The called method itself failed - report its exception, not the reflection wrapper
            System.err.println("Exception for GUI method call: " + method + " " + e.getCause());
            e.getCause().printStackTrace();
        }catch (Exception e){
            System.err.println("Exception for GUI method call: " + method + " " + e);
        }
    }
}
