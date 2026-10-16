package pl.siarko.di;

/**
 * Thrown when ObjectManager can not create or inject an object
 */
public class DependencyInjectionException extends RuntimeException {

    public DependencyInjectionException(String message) {
        super(message);
    }

    public DependencyInjectionException(String message, Throwable cause) {
        super(message, cause);
    }
}
