package pl.siarko.sketch.util.events;

public interface IEventReceiver<D> {
    void handle(D data);
}
