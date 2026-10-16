package pl.siarko.di;

import java.lang.annotation.ElementType;
import java.lang.annotation.Retention;
import java.lang.annotation.RetentionPolicy;
import java.lang.annotation.Target;

@Retention(RetentionPolicy.RUNTIME)
@Target(ElementType.FIELD)
public @interface AutoDependency {
    InstanceType instanceType() default InstanceType.EXISTING;
    boolean injectParent() default false;

}
