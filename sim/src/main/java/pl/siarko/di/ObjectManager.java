package pl.siarko.di;

import java.lang.reflect.*;
import java.util.Collection;
import java.util.HashMap;

public class ObjectManager {

    /* Singleton - but optional */
    private static ObjectManager instance;

    public static ObjectManager getInstance(){
        if(ObjectManager.instance == null){
            ObjectManager.instance = new ObjectManager();
        }
        return ObjectManager.instance;
    }

    private HashMap<String, Object> registry = new HashMap<>();

    public ObjectManager(){
        this.bindObject(ObjectManager.class, this);
    }

    public <T> void bindObject(Class<T> clazz, T object){
        this.registry.put(clazz.getName(), object);
    }

    /**
     * The one instance of the class (made on first use; registered before its fields are injected, so two singletons
     * may depend on each other)
     */
    public <T> T get(Class<T> clazz){
        if(registry.containsKey(clazz.getName())){
            return (T) registry.get(clazz.getName());
        }
        T object = construct(clazz, new ParameterList());
        registry.put(clazz.getName(), object);
        this.populateFields(clazz, object);
        return object;
    }

    /** A new instance, not registered (get still gives the singleton) */
    public <T> T create(Class<T> clazz){
        return this.create(clazz, new ParameterList());
    }

    /** A new instance with constructor parameters of these types taken from params (e.g. the parent), not registered */
    public <T> T create(Class<T> clazz, ParameterList params){
        T object = construct(clazz, params);
        this.populateFields(clazz, object);
        return object;
    }

    private <T> T construct(Class<T> clazz, ParameterList params){
        Constructor<?>[] constructors = clazz.getConstructors();
        Constructor<?> constructor = this.determineValidConstructor(constructors);
        if(constructor == null){
            throw new DependencyInjectionException("Could not initialize class "+clazz.getName()
                    + " - no suitable constructor (use a single constructor, @AutoConstructor or a no-arg one)");
        }
        Object object = null;
        Object[] arguments = new Object[constructor.getParameterCount()];
        int i = 0;
        for (Parameter parameter: constructor.getParameters()) {
            // by type: without javac -parameters the names are arg0, arg1...
            Object preAssignedParam = params.getForType(parameter.getType());
            arguments[i] = preAssignedParam != null ? preAssignedParam : this.get(parameter.getType());
            i++;
        }

        try {
            object = constructor.newInstance(arguments);
        } catch (InvocationTargetException e) {
            // Exception thrown by the constructor itself - report the real cause
            throw new DependencyInjectionException("Error creating object of class "+clazz.getName(), e.getCause());
        } catch (ReflectiveOperationException e) {
            throw new DependencyInjectionException("Error creating object of class "+clazz.getName(), e);
        }
        return (T) object;
    }

    private Constructor<?> determineValidConstructor(Constructor<?>[] constructors) {
        if(constructors.length == 1){
            return constructors[0];
        }else{
            for (Constructor<?> c : constructors) {
                if (c.isAnnotationPresent(AutoConstructor.class)){
                    return c;
                }
            }
            for (Constructor<?> c : constructors) {
                if (c.getParameterCount() == 0){
                    return c;
                }
            }
        }
        return null;
    }

    private <T> void populateFields(Class<T> clazz, Object object) {
        for (Field field : clazz.getDeclaredFields()) {
            if(field.getAnnotation(AutoDependency.class) != null){
                Class<?> fieldType = field.getType();
                if(this.isInstantiable(fieldType)){
                    this.injectFieldInstantiable(field, object, field.getAnnotation(AutoDependency.class).instanceType());
                }
            }
            if(field.getAnnotation(AutoCollectionPopulate.class) != null){
                if(Collection.class.isAssignableFrom(field.getType())){ //is a collection
                    this.injectFieldCollection(field, object);
                }
            }
        }
    }

    private void injectFieldCollection(Field field, Object object) {
        assert field.getType().isAssignableFrom(Collection.class);
        /* TODO Implement this*/
        throw new DependencyInjectionException("@AutoCollectionPopulate is not implemented yet (field "
                + field.getDeclaringClass().getName() + "." + field.getName() + ")");

    }

    private void injectFieldInstantiable(Field field, Object target, InstanceType instanceType){
        Object fieldObject;
        if(instanceType.equals(InstanceType.EXISTING)){
            fieldObject = this.get(field.getType());
        }else{
            ParameterList params = new ParameterList();
            if(field.getAnnotation(AutoDependency.class).injectParent()){
                params.set("parent", target);   // a constructor parameter of the target's type gets it
            }
            fieldObject = this.create(field.getType(), params);
        }
        try {
            field.setAccessible(true);
            field.set(target, fieldObject);
        } catch (IllegalAccessException | RuntimeException e) {
            throw new DependencyInjectionException("Could not inject field "
                    + field.getDeclaringClass().getName() + "." + field.getName(), e);
        }
    }

    private boolean isInstantiable(Class<?> fieldType){
        return !fieldType.isInterface() && !Modifier.isAbstract(fieldType.getModifiers());
    }
}
