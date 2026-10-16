package pl.siarko.sketch.io.handlers;

public interface IConnectionEvent {
    void onEvent(EventType type, Object data);
}
