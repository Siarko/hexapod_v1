package pl.siarko.sketch.ui.configurators;

import pl.siarko.sketch.io.LogEntry;
import pl.siarko.sketch.ui.ViewState;
import pl.siarko.di.AutoDependency;
import pl.siarko.robot.gait.GaitPlanner;
import pl.siarko.sketch.kinematics.gait.FreeGait;
import pl.siarko.sketch.kinematics.gait.GaitController;
import pl.siarko.cli.files.HttpFiles;
import pl.siarko.cli.files.RobotFiles;
import pl.siarko.cli.files.SerialFiles;
import pl.siarko.sketch.io.ConnectionChannel;
import pl.siarko.sketch.io.ConnectionManager;
import pl.siarko.sketch.io.RobotLink;
import pl.siarko.sketch.io.ws.Websocket;
import pl.siarko.sketch.uiLib.GUI;
import pl.siarko.sketch.uiLib.element.*;

import java.net.URISyntaxException;

public class ConnectionControls extends AbstractUiConfigurator{

    GUI gui;

    ConnectionManager connectionManager;
    RobotLink robotLink;
    /** The serial port's file transfers (a black box download from the replay panel) */
    private final ConnectionChannel channel;
    @AutoDependency
    private GaitController gaitController;
    @AutoDependency
    private GaitControls gaitControls;
    private Label robotStatus;
    /** Control robot (disabled until connected) */
    private Element robotControlRow;
    private Button markButton;
    /** Calibrate IMU (controlling only) */
    private Button imuLevelButton;
    /** Back to walk / manual after the robot left it by itself (the tip guard, PRESS held) - controlling only */
    private Button resumeButton;
    private Button postureButton;
    private int framesToStatus = 0;
    private Button connectButton;
    private Input ipInput;
    /** The link picked is serial (the address field is for Wi-Fi) */
    private boolean serialPicked = false;
    /**
     * Set by the connection's own thread (WebSocket, jSerialComm - or the draw thread for serial): what connected, the
     * last error. The GUI is changed only in update(), on the draw thread (uiLib is not thread safe).
     */
    private volatile String connectedName = null;
    /** The Wi-Fi address connected to (the address field at the time; the link's own name is "WS") */
    private volatile String wifiAddress = "";
    private volatile String lastError = null;
    /** What the connect button shows now: the connection's name, null = Connect */
    private String shownName = "";

    public ConnectionControls(GUI gui, ConnectionManager connectionManager, RobotLink robotLink){
        this.gui = gui;
        this.connectionManager = connectionManager;
        this.robotLink = robotLink;
        this.channel = new ConnectionChannel(connectionManager);
    }

    static final String CONNECT_FIRST = "Connect to the robot first (Connect above)";
    static final String CONTROL_FIRST = "Tick Control robot first - watching, the robot takes no commands";

    /**
     * Every frame (docs/simulator.md "What is shown"): the robot's commands belong to Walk / Manual - hidden in Blackbox
     * (a recording is only watched), STAND UP / LIE DOWN to Walk; what the mode shows but can't act now is disabled
     * with the reason as its tooltip; the status line a few times a second
     */
    public void update() {
        if (robotStatus == null) {
            return;
        }
        boolean connected = robotLink.isConnected();
        boolean controlling = connected && robotLink.isControlling();
        updateConnectButton(connected);
        robotControlRow.setDisabled(connected ? null : CONNECT_FIRST);
        markButton.setDisabled(connected ? null : CONNECT_FIRST + " - the mark goes into its black box");
        ViewState view = gaitControls.getView();
        boolean commands = view.getMode() != ViewState.Mode.BLACKBOX;
        robotControlRow.setActive(commands);
        markButton.setActive(commands);
        resumeButton.setActive(commands);
        imuLevelButton.setActive(commands);
        postureButton.setActive(view.getMode() == ViewState.Mode.WALK);
        ipInput.setDisabled(connected ? "Connected - disconnect to change the address"
                : serialPicked ? "Serial finds the robot's USB port itself - the address is for Wi-Fi" : null);
        resumeButton.setDisabled(!connected ? CONNECT_FIRST : !controlling ? CONTROL_FIRST
                : !view.robotFollowsMode() ? "Blackbox mode leaves the robot as it is - pick Walk or Manual"
                : !robotLink.canResume() ? "Only after the robot left walk / manual by itself (tipped over, PRESS held, "
                        + "the controller lost) - it is in " + robotLink.getMode() + " now"
                : null);
        resumeButton.setText(robotLink.isManual() ? "Back to MANUAL" : "Back to WALK");
        imuLevelButton.setDisabled(!connected ? CONNECT_FIRST : !controlling ? CONTROL_FIRST : null);
        // the posture button acts on the local gait, or on the robot when controlling it - connected without
        // control, or replaying a recording, it would do nothing
        postureButton.setDisabled(view.postureButtonUseful(robotLink.isControlling()) ? null
                : view.getMode() == ViewState.Mode.BLACKBOX ? "A recording plays - nothing to stand up or lie down"
                : CONTROL_FIRST);
        if (--framesToStatus > 0) {
            return;
        }
        framesToStatus = 15;
        String error = lastError;
        robotStatus.set(connected ? "connected: " + connectedName : error != null ? "Error: " + error : "not connected");
        postureButton.setText(isUp() ? "LIE DOWN" : "STAND UP");
    }

    /** The connect button and the address field follow the connection (polled - the events come from other threads) */
    private void updateConnectButton(boolean connected) {
        String name = connected ? (connectedName != null ? connectedName : "") : null;
        if (java.util.Objects.equals(name, shownName)) {
            return;
        }
        shownName = name;
        if (name != null) {
            connectButton.getStyleContainer().addParentStyleClassName("red");
            connectButton.setText(name.isEmpty() ? "Disconnect" : "Disconnect (" + name + ")");
            ipInput.addFlag(Element.FLAG_DISABLED);
        } else {
            connectButton.getStyleContainer().removeParentStyleClassName("red");
            connectButton.setText("Connect");
            ipInput.removeFlag(Element.FLAG_DISABLED);
        }
    }

    /** The robot link for the view label: "Wi-Fi <address>" / "serial <port>", null when not connected */
    public String describeLink() {
        String name = connectedName;
        if (!robotLink.isConnected() || name == null) {
            return null;
        }
        return name.equals("WS") ? "Wi-Fi " + wifiAddress : "serial " + name;
    }

    /**
     * The robot's SD card over the link connected (Wi-Fi: its HTTP file API, serial: the file messages), null if not
     * connected. The telemetry stops until closeFiles() - a download or the telemetry, not both (user, 2026-10-24).
     * Called from a worker thread.
     */
    public RobotFiles openFiles() {
        String name = connectedName;
        if (!robotLink.isConnected() || name == null) {
            return null;
        }
        robotLink.setTelemetry(false);
        if (name.equals("WS")) {
            return new HttpFiles(wifiAddress);
        }
        channel.open();
        return new SerialFiles(channel);
    }

    /** The transfer is over: the telemetry back on */
    public void closeFiles() {
        channel.close();
        if (robotLink.isConnected()) {
            robotLink.setTelemetry(true);
        }
    }

    /** Standing (or getting up): the robot when controlling it, else the local free gait */
    private boolean isUp() {
        if (robotLink.isControlling()) {
            return robotLink.isActive();
        }
        if (gaitController.getGaitById(GaitController.GAIT_ID.FREE) instanceof FreeGait freeGait) {
            GaitPlanner.Posture posture = freeGait.getPlanner().getPosture();
            return posture != GaitPlanner.Posture.RESTING && posture != GaitPlanner.Posture.LYING_DOWN;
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
        configureRobotRow();
        configureConnectButton();
        listenToConnection();
    }

    /** The status line, Control robot, Mark in log, STAND UP / LIE DOWN */
    private void configureRobotRow() {
        robotStatus = gui.getById(Label.class, "robotStatus");
        robotControlRow = gui.getById("robotControlRow");
        markButton = gui.getById(Button.class, "markBtn");
        markButton.setOnClick(event -> robotLink.markInLog());
        resumeButton = gui.getById(Button.class, "resumeBtn");
        resumeButton.setOnClick(event -> robotLink.resume());
        imuLevelButton = gui.getById(Button.class, "imuLevelBtn");
        imuLevelButton.setOnClick(event -> robotLink.calibrateImu());   // the robot checks it lies still (robotState)
        postureButton = gui.getById(Button.class, "postureBtn");
        postureButton.setOnClick(event -> togglePosture());
        Checkbox robotControl = gui.getById(Checkbox.class, "robotControl");
        robotControl.setOnChange(event -> robotLink.setControlling(((Checkbox) event.getInitiator()).isChecked()));
    }

    /** Connect / Disconnect with the link picked (Wi-Fi: the address field) */
    private void configureConnectButton() {
        Button connect = (Button) gui.getById("connectBtn");
        Input ipInput = (Input) gui.getById("ipInput");
        this.connectButton = connect;
        this.ipInput = ipInput;
        DropdownList connectionType = (DropdownList) gui.getById("connectType");
        connectionType.onOptionSelect(event -> {
            serialPicked = !((DropdownListOption)event.getInitiator()).getValue().equals(Websocket.CONNECTION_ID);
        });
        connect.setOnClick(event -> {
            if(connectionManager.isConnected()){
                connectionManager.close();
                return;
            }
            ConnectionManager.ConnectionConfig config = connectionManager.createConfig();
            wifiAddress = ipInput.get().replaceFirst("/ws$", "");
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
    }

    /** The connection's events to RobotLink - they run on the connection's thread */
    private void listenToConnection() {
        // these run on the connection's thread: no GUI here (update() follows the connection)
        connectionManager.setConnectHandler((type, data) -> {
            connectedName = (String) data;
            lastError = null;
            // Wi-Fi or serial alike: telemetry only - any other first message would take the control token
            robotLink.onConnected();
        });
        connectionManager.setDisconnectHandler((type, data) -> {
            connectedName = null;
            robotLink.onDisconnected();
        });
        connectionManager.setErrorHandler((type, data) -> {
            lastError = String.valueOf(data);
            robotLink.note("link error: " + lastError, LogEntry.Level.ERROR);
            System.err.println("Connection: " + data);
        });
        // tokenInfo, robotState, telemetry: RobotLink (the token is shown in the status line)
        connectionManager.setJsonMessageHandler((object, port) -> {
            channel.offer(object);
            robotLink.handle(object);
        });
        // the serial port's lines: a file transfer's FILE: lines (the log is printed by Serial itself)
        connectionManager.setMessageHandler((type, data) -> {
            if (data instanceof String line && line.startsWith("FILE:")) {
                channel.offer(line);
            }
        });
    }
}
