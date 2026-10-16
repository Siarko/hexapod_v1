package pl.siarko.sketch.io.serial;

import com.fazecast.jSerialComm.SerialPort;
import processing.data.JSONObject;

public interface IJSONDataHandler {
    public void handle(JSONObject object, SerialPort port);
}
