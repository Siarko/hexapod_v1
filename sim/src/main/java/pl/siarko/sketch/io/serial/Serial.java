package pl.siarko.sketch.io.serial;


import com.fazecast.jSerialComm.SerialPort;
import com.fazecast.jSerialComm.SerialPortEvent;
import com.fazecast.jSerialComm.SerialPortMessageListener;
import pl.siarko.sketch.io.ConnectionManager;
import pl.siarko.sketch.io.IConnection;
import pl.siarko.sketch.io.handlers.EventType;
import pl.siarko.sketch.io.handlers.IConnectionEvent;
import processing.data.JSONObject;

import java.util.HashMap;

public class Serial implements SerialPortMessageListener, IConnection {

    private final String UART_STRING = "CP2102";
    /** firmware src/web/serialLink.h */
    public static final int BAUD = 921600;
    public static final String CONNECTION_ID = "serial";

    public SerialPort activePort = null;

    private IConnectionEvent eventHandler = null;
    private HashMap<String, IJSONDataHandler> jsonDataHandlers = new HashMap<>();
    private String JsonDataPrefix = null;

    public boolean findAndConnect() {
        SerialPort[] ports = SerialPort.getCommPorts();
        boolean result = false;
        for (SerialPort port : ports) {
            if (port.getPortDescription().contains(this.UART_STRING)) {
                System.out.println("Found valid hexapod serial port -> " + port.getSystemPortName());
                SerialPort p = SerialPort.getCommPort(port.getSystemPortName());
                if (!p.isOpen()) {
                    p.setComPortParameters(BAUD, 8, SerialPort.ONE_STOP_BIT, SerialPort.NO_PARITY);
                    p.setComPortTimeouts(SerialPort.TIMEOUT_NONBLOCKING, 1000, 1000);
                    if (p.openPort()) {
                        this.activePort = p;
                        result = true;
                        p.addDataListener(this);
                        System.out.println("Connected to hexapod on " + port.getSystemPortName());
                    } else {
                        this.activePort = null;
                        String error = "Could not open " + p.getSystemPortName()
                                + " (error code " + p.getLastErrorCode() + ", location " + p.getLastErrorLocation() + ")";
                        System.err.println(error);
                        this.emit(EventType.ERROR, error);
                    }
                }else{
                    System.out.println("Serial port "+port.getSystemPortName()+" is already open");
                }
            }
        }
        if(result){
            this.emit(EventType.CONNECT, this.activePort.getSystemPortName());
        }
        return result;
    }

    public SerialPort getActivePort() {
        return activePort;
    }

    public void close() {
        if (this.activePort != null) {
            this.activePort.closePort();
            if(this.eventHandler != null){
                this.eventHandler.onEvent(EventType.DISCONNECT, this.activePort.getSystemPortName());
            }
        }
    }

    @Override
    public void onEvent(IConnectionEvent handler) {
        this.eventHandler = handler;
    }

    public boolean isConnected(){
        return (this.activePort != null && this.activePort.isOpen());
    }

    /** One message per line (the robot reads lines, firmware src/web/serialLink.h) */
    public void sendText(String data) {
        if (this.activePort != null) {
            byte[] bytes = (data.endsWith("\n") ? data : data + "\n").getBytes();
            int written = this.activePort.writeBytes(bytes, bytes.length);
            if (written != bytes.length) {
                this.emit(EventType.ERROR, "Could not send data to UART: written " + written + " of " + bytes.length + " bytes");
            }
        } else {
            this.emit(EventType.ERROR, "Could not send data to UART, connection not active");
        }
    }

    private void emit(EventType type, Object data){
        if (this.eventHandler != null) {
            this.eventHandler.onEvent(type, data);
        }
    }

    public byte[] getMessageDelimiter() {
        return new byte[]{(byte) '\n'};
    }

    public boolean delimiterIndicatesEndOfMessage() {
        return true;
    }

    @Override
    public int getListeningEvents() {
        return SerialPort.LISTENING_EVENT_DATA_RECEIVED|SerialPort.LISTENING_EVENT_PORT_DISCONNECTED;
    }

    @Override
    public void serialEvent(SerialPortEvent serialPortEvent) {
        if (serialPortEvent.getEventType() == SerialPort.LISTENING_EVENT_DATA_RECEIVED) {
            byte[] newData = serialPortEvent.getReceivedData();
            StringBuilder message = new StringBuilder();
            for (byte newDatum : newData) {
                //if not carriage return or new line
                if (newDatum != 13 && newDatum != 10) {
                    message.append((char) newDatum);
                }
            }
            // the robot's own log lines (its messages are "JSON:..." - 15 a second)
            if (getJsonDataPrefix() == null || !message.toString().startsWith(getJsonDataPrefix())) {
                System.out.println("ROBOT: " + message);
            }
            // Runs on jSerialComm's thread - an exception here would silently stop the listener
            try {
                this.executeJsonDataHandler(message.toString(), activePort);
            } catch (RuntimeException e) {
                System.err.println("Failed to handle serial message '" + message + "': " + e);
                e.printStackTrace();
                this.emit(EventType.ERROR, "Invalid message from hexapod: " + e.getMessage());
            }
            this.emit(EventType.MESSAGE, message.toString());
        }
        if(serialPortEvent.getEventType() == SerialPort.LISTENING_EVENT_PORT_DISCONNECTED && this.activePort != null){
            this.emit(EventType.DISCONNECT, this.activePort.getSystemPortName());
            this.activePort.removeDataListener();
            this.activePort.closePort();
            this.activePort = null;
        }

    }


    public void onJsonMessage(String messageType, IJSONDataHandler handler){
        this.jsonDataHandlers.put(messageType, handler);
    }

    private boolean executeJsonDataHandler(String message, SerialPort port){
        if(getJsonDataPrefix() == null){return false;}
        if(getJsonDataPrefix().length() == 0 || message.startsWith(getJsonDataPrefix())){
            String msg = message.substring(getJsonDataPrefix().length());
            JSONObject json = JSONObject.parse(msg);
            String type = json.getString("type");
            if(this.jsonDataHandlers.containsKey(type)){
                this.jsonDataHandlers.get(type).handle(json, port);
            }
            this.emit(EventType.MESSAGE_JSON, json);
            return true;
        }
        return false;
    }

    public String getJsonDataPrefix() {
        return JsonDataPrefix;
    }

    public void setJsonDataPrefix(String jsonDataPrefix) {
        JsonDataPrefix = jsonDataPrefix;
    }

    @Override
    public void connect(ConnectionManager.ConnectionConfig config) {
        this.findAndConnect();
    }
}
