package pl.siarko.sketch.io;

import pl.siarko.sketch.io.handlers.IConnectionEvent;
import pl.siarko.sketch.io.serial.IJSONDataHandler;

public interface IConnection {

    void connect(ConnectionManager.ConnectionConfig config);

    boolean isConnected();

    void close();

    void onEvent(IConnectionEvent handler);

    void sendText(String message);

    void onJsonMessage(String messageType, IJSONDataHandler handler);

}
