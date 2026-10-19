package pl.siarko.sketch.ui.configurators;

import pl.siarko.di.AutoDependency;
import pl.siarko.robot.gait.GaitPlanner;
import pl.siarko.sketch.Config;
import pl.siarko.sketch.kinematics.gait.FreeGait;
import pl.siarko.sketch.kinematics.gait.GaitController;
import pl.siarko.sketch.data.TokenManager;
import pl.siarko.sketch.io.ConnectionManager;
import pl.siarko.sketch.io.RobotLink;
import pl.siarko.sketch.io.handlers.EventType;
import pl.siarko.sketch.io.handlers.IConnectionEvent;
import pl.siarko.sketch.io.ws.Websocket;
import pl.siarko.sketch.uiLib.GUI;
import pl.siarko.sketch.uiLib.element.*;
import processing.core.PVector;
import processing.data.JSONObject;

import java.net.URISyntaxException;

public class ConnectionControls extends AbstractUiConfigurator{

    GUI gui;

    ConnectionManager connectionManager;
    RobotLink robotLink;
    @AutoDependency
    private GaitController gaitController;
    private Label robotStatus;
    private Button postureButton;
    private int framesToStatus = 0;

    public ConnectionControls(GUI gui, ConnectionManager connectionManager, RobotLink robotLink){
        this.gui = gui;
        this.connectionManager = connectionManager;
        this.robotLink = robotLink;
    }

    /** Every frame: the robot status line (refreshed a few times a second) */
    public void update() {
        if (--framesToStatus > 0 || robotStatus == null) {
            return;
        }
        framesToStatus = 15;
        String line = robotLink.describe();
        if (robotLink.isControlling() && robotLink.isConnected()) {
            if (!robotLink.hasControl()) {
                line += " | NO CONTROL";       // another remote holds the token
            } else if (!robotLink.accepts()) {
                line += " | not walking";      // menu, calibration, gait not started
            } else {
                line += robotLink.isActive() ? " | UP" : " | DOWN";
            }
        }
        robotStatus.set(line);
        postureButton.setText(isUp() ? "LIE DOWN" : "STAND UP");
    }

    /** Standing (or getting up): the robot when controlling it, else the local free gait */
    private boolean isUp() {
        if (robotLink.isControlling()) {
            return robotLink.isActive();
        }
        if (gaitController.getGaitById(GaitController.GAIT_ID.FREE) instanceof FreeGait freeGait) {
            GaitPlanner.Posture posture = freeGait.getPlanner().getPosture();
            return posture == GaitPlanner.Posture.STANDING || posture == GaitPlanner.Posture.STANDING_UP;
        }
        return false;
    }

    /** STAND UP / LIE DOWN: the robot when controlling it, the local free gait when not connected */
    public void togglePosture() {
        if (robotLink.isControlling()) {
            robotLink.toggleActive();
        } else if (!robotLink.isConnected()
                && gaitController.getGaitById(GaitController.GAIT_ID.FREE) instanceof FreeGait freeGait) {
            freeGait.toggleRest();
        }
    }

    @Override
    public void configure() {
        Button connect = (Button) gui.getById("connectBtn");
        Button tokenControl = (Button) gui.getById("tokenControl");
        Input ipInput = (Input) gui.getById("ipInput");
        Joystick joyLeft = (Joystick)gui.getById("joyLeft");
        Joystick joyRight = (Joystick)gui.getById("joyRight");
        robotStatus = gui.getById(Label.class, "robotStatus");
        postureButton = gui.getById(Button.class, "postureBtn");
        postureButton.setOnClick(event -> togglePosture());
        Checkbox robotControl = gui.getById(Checkbox.class, "robotControl");
        robotControl.setOnChange(event -> robotLink.setControlling(((Checkbox) event.getInitiator()).isChecked()));

        tokenControl.setOnClick(event -> {
            if(TokenManager.isUserNone()){
                connectionManager.sendText("{\"type\":\"tokenInfo\"}");
            }else if(TokenManager.isUserCurrent()){
                connectionManager.sendText("{\"type\":\"tokenFree\"}");
            }else{
                connectionManager.sendText("{\"type\":\"tokenFree\"}");
            }
        });

        DropdownList connectionType = (DropdownList) gui.getById("connectType");
        connectionType.onOptionSelect(event -> {
            if(((DropdownListOption)event.getInitiator()).getValue().equals(Websocket.CONNECTION_ID)){
                ipInput.setActive(true);
            }else{
                ipInput.setActive(false);
            }
        });
        connect.setOnClick(event -> {
            if(connectionManager.isConnected()){
                connectionManager.close();
                return;
            }
            ConnectionManager.ConnectionConfig config = connectionManager.createConfig();
            if(connectionType.getValue().equals(Websocket.CONNECTION_ID)){
                try {
                    config.setTarget("ws://"+ipInput.get());
                    ipInput.setError(null);
                } catch (URISyntaxException e) {
                    ipInput.setError(e.getMessage());
                    return;
                }
            }
            connectionManager.connect(connectionType.getValue(), config);
        });

        connectionManager.setConnectHandler((type, data) -> {
            String message = (String) data;
            connect.getStyleContainer().addParentStyleClassName("red");
            connect.setText("Disconnect ("+message+")");
            ipInput.addFlag(Element.FLAG_DISABLED);
        });
        connectionManager.setDisconnectHandler(((type, data) -> {
            connect.getStyleContainer().removeParentStyleClassName("red");
            connect.setText("Connect");
            ipInput.removeFlag(Element.FLAG_DISABLED);
        }));
        connectionManager.setMessageHandler(((type, data) -> {
            String message = (String) data;
        }));

        Websocket websocketConnection = (Websocket) connectionManager.getConnectionRawObject(Websocket.CONNECTION_ID);
        websocketConnection.onEvent(new IConnectionEvent() {
            @Override
            public void onEvent(EventType type, Object data) {
                if(type.equals(EventType.CONNECT)){
                    tokenControl.setActive(true);
                    // telemetry only: any other first message would take the control token from the phone
                    robotLink.onConnected();
                }
                if(type.equals(EventType.DISCONNECT)){
                    tokenControl.setActive(false);
                }
            }
        });

        connectionManager.setJsonMessageHandler((object, port) -> {
            String type = (String) object.get("type");
            JSONObject data = (JSONObject) object.get("data");
            robotLink.handle(object);

            if(type.equals("tokenInfo")){
                int tokenState = data.getInt("token");
                TokenManager.setTokenState(tokenState);
                if(TokenManager.isUserNone()){
                    tokenControl.setText("Grab token");
                }else if(!TokenManager.isUserCurrent()){
                    tokenControl.setText("Revoke token");
                }else{
                    tokenControl.setText("Drop token");
                }
            }
            if(type.equals("adminRetransmission")){
                String subtype = data.getString("type");
                JSONObject subData = data.getJSONObject("data");
                if(subtype.equals("controlUpdate")){
                    JSONObject left = subData.getJSONObject("joyLeft");
                    JSONObject right = subData.getJSONObject("joyRight");
                    joyLeft.setValues(new PVector(left.getInt("x"), left.getInt("y")));
                    joyRight.setValues(new PVector(right.getInt("x"), right.getInt("y")));
                    long packetTime = subData.getLong("time");
                    long milis = System.currentTimeMillis();
                    System.out.println("Packet time diff: "+(milis-packetTime));

                }
            }
        });
    }
}
