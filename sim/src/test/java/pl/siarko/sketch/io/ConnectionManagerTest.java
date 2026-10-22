package pl.siarko.sketch.io;

import org.junit.jupiter.api.Test;
import pl.siarko.sketch.io.handlers.EventType;
import pl.siarko.sketch.io.handlers.IConnectionEvent;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

class ConnectionManagerTest {

    /** Like the serial port: connect() reports CONNECT at once, close() reports DISCONNECT at once */
    static class FakeConnection implements IConnection {
        final List<String> sent = new ArrayList<>();
        IConnectionEvent handler;
        boolean connected;
        int closes;

        @Override
        public void connect(ConnectionManager.ConnectionConfig config) {
            connected = true;
            handler.onEvent(EventType.CONNECT, "fake");
        }

        @Override
        public boolean isConnected() {
            return connected;
        }

        @Override
        public void close() {
            closes++;
            if (connected) {
                connected = false;
                handler.onEvent(EventType.DISCONNECT, "closed");
            }
        }

        @Override
        public void onEvent(IConnectionEvent handler) {
            this.handler = handler;
        }

        @Override
        public void sendText(String message) {
            sent.add(message);
        }
    }

    @Test
    void theConnectHandlerCanSendAtOnce() {
        // 96146db: the serial port reported CONNECT from inside connect(), before the manager knew it - the
        // telemetry request sent by the handler went nowhere and the simulator's model never moved
        ConnectionManager manager = new ConnectionManager();
        FakeConnection serial = new FakeConnection();
        manager.addConnectionMethod("serial", serial);
        manager.setConnectHandler((type, data) -> manager.sendText("telemetry on"));
        manager.connect("serial", manager.createConfig());
        assertEquals(List.of("telemetry on"), serial.sent);
    }

    @Test
    void onlyTheActiveConnectionsEventsCount() {
        ConnectionManager manager = new ConnectionManager();
        FakeConnection a = new FakeConnection(), b = new FakeConnection();
        manager.addConnectionMethod("a", a);
        manager.addConnectionMethod("b", b);
        List<String> events = new ArrayList<>();
        manager.setConnectHandler((type, data) -> events.add("connect"));
        manager.setDisconnectHandler((type, data) -> events.add("disconnect " + data));
        manager.setErrorHandler((type, data) -> events.add("error " + data));
        manager.connect("a", manager.createConfig());
        manager.connect("b", manager.createConfig());
        // switching: a closed (its own DISCONNECT while still active) and the switch reported too
        assertEquals(1, a.closes);
        assertEquals(List.of("connect", "disconnect closed", "disconnect switched", "connect"), events);
        // a late event of the old connection (a WebSocket's onClose / onError) does not count
        events.clear();
        a.handler.onEvent(EventType.DISCONNECT, "late");
        a.handler.onEvent(EventType.ERROR, "late");
        assertTrue(events.isEmpty());
        assertTrue(manager.isConnected());
    }
}
