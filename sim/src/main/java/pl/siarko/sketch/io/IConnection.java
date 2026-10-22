package pl.siarko.sketch.io;

import pl.siarko.sketch.io.handlers.IConnectionEvent;

public interface IConnection {

    void connect(ConnectionManager.ConnectionConfig config);

    boolean isConnected();

    void close();

    void onEvent(IConnectionEvent handler);

    void sendText(String message);

}
