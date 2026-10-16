package pl.siarko.sketch.io.ws;

import org.java_websocket.client.WebSocketClient;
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

    private WsClient client = null;

    ArrayDeque<IConnectionEvent> connectionEventHandlers = new ArrayDeque<>();
    private HashMap<String, IJSONDataHandler> jsonDataHandlers = new HashMap<>();

    @Override
    public void connect(ConnectionManager.ConnectionConfig config) {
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
        this.client.close();
    }

    @Override
    public void onEvent(IConnectionEvent handler) {
        connectionEventHandlers.add(handler);
    }

    @Override
    public void sendText(String message) {
        this.client.send(message);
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
            try{
                JSONObject json = JSONObject.parse(message);
                String type = json.getString("type");
                executeEventHandlers(EventType.MESSAGE_JSON, json);
                if(!jsonDataHandlers.containsKey(type)){
                    return;
                }
                jsonDataHandlers.get(type).handle(json, null);
            }catch (RuntimeException ignored){}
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
