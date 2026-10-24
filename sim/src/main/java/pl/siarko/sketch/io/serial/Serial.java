package pl.siarko.sketch.io.serial;


import com.fazecast.jSerialComm.SerialPort;
import com.fazecast.jSerialComm.SerialPortEvent;
import com.fazecast.jSerialComm.SerialPortMessageListener;
import pl.siarko.sketch.io.ConnectionManager;
import pl.siarko.sketch.io.IConnection;
import pl.siarko.sketch.io.handlers.EventType;
import pl.siarko.sketch.io.handlers.IConnectionEvent;
import processing.data.JSONObject;

import java.nio.charset.StandardCharsets;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.Consumer;

public class Serial implements SerialPortMessageListener, IConnection {

    private final String UART_STRING = "CP2102";
    /** firmware src/web/serialLink.h */
    public static final int BAUD = 921600;
    public static final String CONNECTION_ID = "serial";

    /**
     * The open port, null if none. Set on the draw thread, cleared by close() or by jSerialComm's thread when the port
     * goes away (whoever clears it closes the port and reports DISCONNECT, once); every use reads it once.
     */
    private final AtomicReference<SerialPort> activePort = new AtomicReference<>();
    /**
     * "JSON:" lines that are not JSON: bytes lost on the USB link (921600 Bd - the CP2102's buffer lasts ~6 ms; behind
     * the hub a line lost its end, 2026-10-24). Skipped with a one-line warning - not a bug of ours
     */
    private volatile long damagedLines = 0;

    private IConnectionEvent eventHandler = null;
    private String JsonDataPrefix = null;
    /** The robot's lines that are not messages (its log, FILE: transfers) - the log printed unless replaced */
    private volatile Consumer<String> logHandler = line -> {
        if (!line.startsWith("FILE:")) {   // a black box download (the simulator's replay panel)
            System.out.println("ROBOT: " + line);
        }
    };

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
                        this.activePort.set(p);
                        result = true;
                        p.addDataListener(this);
                        System.out.println("Connected to hexapod on " + port.getSystemPortName());
                        break;      // one port - more CP2102 adapters would stay open and listening
                    } else {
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
        SerialPort open = this.activePort.get();
        if(result && open != null){
            this.emit(EventType.CONNECT, open.getSystemPortName());
        }else if(!result){
            this.emit(EventType.ERROR, "No hexapod serial port (" + UART_STRING + ") found");
        }
        return result;
    }

    /** Not synchronized with sendText: a blocked write must not stall a disconnect */
    public void close() {
        release(activePort.getAndSet(null));
    }

    /** Close a port this thread took out of activePort and report it - null: someone else already did */
    private void release(SerialPort port) {
        if (port == null) {
            return;
        }
        port.removeDataListener();
        port.closePort();
        if(this.eventHandler != null){
            this.eventHandler.onEvent(EventType.DISCONNECT, port.getSystemPortName());
        }
    }

    @Override
    public void onEvent(IConnectionEvent handler) {
        this.eventHandler = handler;
    }

    public boolean isConnected(){
        SerialPort port = this.activePort.get();
        return port != null && port.isOpen();
    }

    /** One message per line (the robot reads lines, firmware src/web/serialLink.h) */
    /** Synchronized: the robot-control timer, the draw and the IO threads send - whole lines, never interleaved */
    public synchronized void sendText(String data) {
        SerialPort port = this.activePort.get();
        if (port != null) {
            byte[] bytes = (data.endsWith("\n") ? data : data + "\n").getBytes(StandardCharsets.UTF_8);
            int written = port.writeBytes(bytes, bytes.length);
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
            // UTF-8 (file names on the SD card), without the line's CR / LF
            int length = newData.length;
            while (length > 0 && (newData[length - 1] == 13 || newData[length - 1] == 10)) {
                length--;
            }
            StringBuilder message = new StringBuilder(new String(newData, 0, length, StandardCharsets.UTF_8));
            // the robot's own log lines (its messages are "JSON:..." - 15 a second)
            if (getJsonDataPrefix() == null || !message.toString().startsWith(getJsonDataPrefix())) {
                logHandler.accept(message.toString());
            }
            // Runs on jSerialComm's thread - an exception here would silently stop the listener
            try {
                this.executeJsonDataHandler(message.toString(), activePort.get());
            } catch (RuntimeException e) {
                System.err.println("Failed to handle serial message '" + message + "': " + e);
                e.printStackTrace();
                this.emit(EventType.ERROR, "Invalid message from hexapod: " + e.getMessage());
            }
            this.emit(EventType.MESSAGE, message.toString());
        }
        if(serialPortEvent.getEventType() == SerialPort.LISTENING_EVENT_PORT_DISCONNECTED){
            release(activePort.getAndSet(null));
        }

    }


    private boolean executeJsonDataHandler(String message, SerialPort port){
        if(getJsonDataPrefix() == null){return false;}
        if(getJsonDataPrefix().length() == 0 || message.startsWith(getJsonDataPrefix())){
            String msg = message.substring(getJsonDataPrefix().length());
            JSONObject json;
            try {
                json = JSONObject.parse(msg);
            } catch (RuntimeException damaged) {
                damagedLines++;
                System.err.println("Serial: a damaged line skipped (" + damagedLines + " so far - bytes lost on the USB link): "
                        + damaged.getMessage());
                return false;
            }
            this.emit(EventType.MESSAGE_JSON, json);
            return true;
        }
        return false;
    }

    /** "JSON:" lines skipped because they were damaged on the way */
    public long getDamagedLines() {
        return damagedLines;
    }

    /** Where the robot's non-message lines go (the CLI: stderr, a file transfer) */
    public void setLogHandler(Consumer<String> handler) {
        this.logHandler = handler;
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
