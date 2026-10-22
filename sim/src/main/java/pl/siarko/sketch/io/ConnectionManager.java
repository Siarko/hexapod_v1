package pl.siarko.sketch.io;

import pl.siarko.sketch.io.handlers.*;
import pl.siarko.sketch.io.serial.IJSONDataHandler;
import processing.data.JSONObject;

import java.net.URI;
import java.net.URISyntaxException;
import java.util.HashMap;

public class ConnectionManager {


    private HashMap<String, IConnection> connections = new HashMap<>();

    /** Read by the robot-control timer thread too */
    private volatile IConnection activeConnection = null;

    private IConnectionEvent connectHandler = null;
    private IConnectionEvent disconnectHandler = null;
    private IConnectionEvent messageHandler = null;
    private IJSONDataHandler jsonMessageHandler = null;
    private IConnectionEvent errorHandler = null;
    private IConnectionEvent generalEvent = null;

    public ConnectionManager addConnectionMethod(String id, IConnection connection){
        this.connections.put(id, connection);
        connection.onEvent((type, data) -> onEventFrom(connection, type, data));
        return this;
    }

    public IConnection getConnectionRawObject(String id){
        if(connections.containsKey(id)){
            return connections.get(id);
        }
        return null;
    }

    public void connect(String connectionId, ConnectionConfig config) {
        if(connections.containsKey(connectionId)){
            IConnection connection = connections.get(connectionId);
            IConnection old = this.activeConnection;
            if(old != null && old != connection){
                // always (a WebSocket still connecting would open later and leak) and while it is still active:
                // the serial port reports its DISCONNECT from inside close(); a WebSocket reports it later, when
                // it no longer counts - so the disconnect is also reported here (the handler must be idempotent)
                old.close();
                if(this.disconnectHandler != null){
                    this.disconnectHandler.onEvent(EventType.DISCONNECT, "switched");
                }
            }
            // active before connecting: the serial port reports CONNECT from inside connect(), and the connect
            // handler sends the telemetry request at once - it went nowhere, the model never moved (2026-10-22)
            this.activeConnection = connection;
            connection.connect(config);
        }
    }

    public ConnectionConfig createConfig() {
        return new ConnectionConfig();
    }

    public boolean isConnected(){
        if(this.activeConnection != null){
            return this.activeConnection.isConnected();
        }
        return false;
    }

    public void close(){
        if(this.activeConnection != null){
            this.activeConnection.close();
        }
    }

    public ConnectionManager setConnectHandler(IConnectionEvent connectHandler) {
        this.connectHandler = connectHandler;
        return this;
    }

    public ConnectionManager setDisconnectHandler(IConnectionEvent disconnectHandler) {
        this.disconnectHandler = disconnectHandler;
        return this;
    }

    public ConnectionManager setMessageHandler(IConnectionEvent messageHandler) {
        this.messageHandler = messageHandler;
        return this;
    }

    public ConnectionManager setErrorHandler(IConnectionEvent errorHandler) {
        this.errorHandler = errorHandler;
        return this;
    }

    public ConnectionManager setEventHandler(IConnectionEvent generalEvent) {
        this.generalEvent = generalEvent;
        return this;
    }

    public ConnectionManager setJsonMessageHandler(IJSONDataHandler handler){
        this.jsonMessageHandler = handler;
        return this;
    }

    public void sendText(String text){
        if(this.isConnected()){
            this.activeConnection.sendText(text);
        }
    }

    /** An event of one of the connections - only the active connection's count (a closed one may report late) */
    private void onEventFrom(IConnection source, EventType type, Object data) {
        if(source != this.activeConnection){
            return;
        }
        if(this.generalEvent != null){
            this.generalEvent.onEvent(type, data);
        }
        if(type.equals(EventType.CONNECT) && this.connectHandler != null){
            this.connectHandler.onEvent(type, data);
        }
        if(type.equals(EventType.DISCONNECT) && this.disconnectHandler != null){
            this.disconnectHandler.onEvent(type, data);
        }
        if(type.equals(EventType.MESSAGE) && this.messageHandler != null){
            this.messageHandler.onEvent(type, data);
        }
        if(type.equals(EventType.MESSAGE_JSON) && this.jsonMessageHandler != null){
            this.jsonMessageHandler.handle((JSONObject) data, null);
        }
        if(type.equals(EventType.ERROR) && this.errorHandler != null){
            this.errorHandler.onEvent(type, data);
        }
    }

    public class ConnectionConfig{
        private URI target;

        public ConnectionConfig setTarget(URI target){
            this.target = target;
            return this;
        }

        public ConnectionConfig setTarget(String target) throws URISyntaxException {
            this.target = new URI(target);
            return this;
        }

        public URI getTarget(){
            return this.target;
        }
    }


}
