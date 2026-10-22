package pl.siarko.sketch.io.ws;

import org.java_websocket.client.WebSocketClient;
import org.java_websocket.exceptions.WebsocketNotConnectedException;
import org.java_websocket.handshake.ServerHandshake;
import pl.siarko.sketch.io.ConnectionManager;
import pl.siarko.sketch.io.IConnection;
import pl.siarko.sketch.io.handlers.EventType;
import pl.siarko.sketch.io.handlers.IConnectionEvent;
import pl.siarko.sketch.io.serial.IJSONDataHandler;
import pl.siarko.sketch.io.serial.Serial;
import processing.data.JSONObject;

import java.net.URI;
import java.util.ArrayDeque;
import java.util.HashMap;

public class Websocket implements IConnection {

    public static final String CONNECTION_ID = "wifi";

    /** Replaced on the draw thread, used by the timer / IO threads */
    private volatile WsClient client = null;

    ArrayDeque<IConnectionEvent> connectionEventHandlers = new ArrayDeque<>();
    private HashMap<String, IJSONDataHandler> jsonDataHandlers = new HashMap<>();

    @Override
    public void connect(ConnectionManager.ConnectionConfig config) {
        if(config.getTarget() == null){
            executeEventHandlers(EventType.ERROR, "WebSocket target address not set");
            return;
        }
        if(this.client != null){
            this.client.close();
        }
        this.client = new WsClient(config.getTarget());
        this.client.setTcpNoDelay(true);
        this.client.connect();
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

    public void onJsonMessage(String messageType, IJSONDataHandler handler){
        this.jsonDataHandlers.put(messageType, handler);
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

        @Override
        public void onOpen(ServerHandshake handshakedata) {
            if(connectionEventHandlers != null){
                executeEventHandlers(EventType.CONNECT, "WS");
            }
        }

        @Override
        public void onMessage(String message) {
            if(connectionEventHandlers != null){
                executeEventHandlers(EventType.MESSAGE, message);
            }
            JSONObject json;
            try{
                json = JSONObject.parse(message);
            }catch (RuntimeException notJson){
                // Plain text message - already delivered as MESSAGE above
                return;
            }
            // Handler errors are real bugs - don't swallow them like non-JSON messages
            try{
                String type = json.getString("type", null);
                executeEventHandlers(EventType.MESSAGE_JSON, json);
                if(type == null || !jsonDataHandlers.containsKey(type)){
                    return;
                }
                jsonDataHandlers.get(type).handle(json, null);
            }catch (RuntimeException e){
                System.err.println("Failed to handle WebSocket message '" + message + "': " + e);
                e.printStackTrace();
                executeEventHandlers(EventType.ERROR, "Failed to handle message: " + e.getMessage());
            }
        }

        @Override
        public void onClose(int code, String reason, boolean remote) {
            if(connectionEventHandlers != null){
                executeEventHandlers(EventType.DISCONNECT, reason);
            }
        }

        @Override
        public void onError(Exception ex) {
            if(connectionEventHandlers != null){
                executeEventHandlers(EventType.ERROR, ex.getMessage());
            }
        }
    }
}
