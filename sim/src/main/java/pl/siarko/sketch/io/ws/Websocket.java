package pl.siarko.sketch.io.ws;

import org.java_websocket.client.WebSocketClient;
import org.java_websocket.exceptions.WebsocketNotConnectedException;
import org.java_websocket.handshake.ServerHandshake;
import pl.siarko.sketch.io.ConnectionManager;
import pl.siarko.sketch.io.IConnection;
import pl.siarko.sketch.io.handlers.EventType;
import pl.siarko.sketch.io.handlers.IConnectionEvent;
import processing.data.JSONObject;

import java.net.URI;
import java.util.ArrayDeque;

public class Websocket implements IConnection {

    public static final String CONNECTION_ID = "wifi";

    /** Replaced on the draw thread, used by the timer / IO threads */
    private volatile WsClient client = null;

    ArrayDeque<IConnectionEvent> connectionEventHandlers = new ArrayDeque<>();

    @Override
    public void connect(ConnectionManager.ConnectionConfig config) {
        if(config.getTarget() == null){
            executeEventHandlers(EventType.ERROR, "WebSocket target address not set");
            return;
        }
        // the new client first: closing an unopened one may call its onClose right here - it must already be stale
        WsClient old = this.client;
        WsClient fresh = new WsClient(config.getTarget());
        fresh.setTcpNoDelay(true);
        this.client = fresh;
        if(old != null){
            old.close();
        }
        fresh.connect();
    }

    @Override
    public boolean isConnected() {
        return this.client != null && this.client.isOpen();
    }

    @Override
    public void close() {
        if(this.client != null){
            this.client.close();
        }
    }

    @Override
    public void onEvent(IConnectionEvent handler) {
        connectionEventHandlers.add(handler);
    }

    @Override
    public void sendText(String message) {
        WsClient c = this.client;
        if(c == null || !c.isOpen()){
            executeEventHandlers(EventType.ERROR, "Could not send data over WebSocket, connection not active");
            return;
        }
        try{
            c.send(message);
        }catch (WebsocketNotConnectedException closedMeanwhile){
            // closed between the check and the send (callers on the draw thread don't catch)
            executeEventHandlers(EventType.ERROR, "Could not send data over WebSocket, connection closed");
        }
    }

    void executeEventHandlers(EventType type, Object data){
        for (IConnectionEvent e : this.connectionEventHandlers) {
            e.onEvent(type, data);
        }
    }

    private class WsClient extends WebSocketClient{

        public WsClient(URI serverUri) {
            super(serverUri);
        }

        /** A replaced client's late callbacks (closing, an error) don't count */
        private boolean isCurrent() {
            return this == client;
        }

        @Override
        public void onOpen(ServerHandshake handshakedata) {
            if(isCurrent()){
                executeEventHandlers(EventType.CONNECT, "WS");
            }
        }

        @Override
        public void onMessage(String message) {
            if(!isCurrent()){
                return;
            }
            executeEventHandlers(EventType.MESSAGE, message);
            JSONObject json;
            try{
                json = JSONObject.parse(message);
            }catch (RuntimeException notJson){
                // Plain text message - already delivered as MESSAGE above
                return;
            }
            // Handler errors are real bugs - don't swallow them like non-JSON messages
            try{
                executeEventHandlers(EventType.MESSAGE_JSON, json);
            }catch (RuntimeException e){
                System.err.println("Failed to handle WebSocket message '" + message + "': " + e);
                e.printStackTrace();
                executeEventHandlers(EventType.ERROR, "Failed to handle message: " + e.getMessage());
            }
        }

        @Override
        public void onClose(int code, String reason, boolean remote) {
            if(isCurrent()){
                executeEventHandlers(EventType.DISCONNECT, reason);
            }
        }

        @Override
        public void onError(Exception ex) {
            if(isCurrent()){
                executeEventHandlers(EventType.ERROR, ex.getMessage());
            }
        }
    }
}
