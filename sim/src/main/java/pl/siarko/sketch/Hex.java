package pl.siarko.sketch;

import pl.siarko.di.AutoDependency;
import pl.siarko.di.ObjectManager;
import pl.siarko.sketch.io.ConnectionManager;
import pl.siarko.sketch.io.Gamepad;
import pl.siarko.sketch.io.KeyEventManager;
import pl.siarko.sketch.io.MouseEventManager;
import pl.siarko.sketch.io.serial.Serial;
import pl.siarko.sketch.io.ws.Websocket;
import pl.siarko.sketch.kinematics.HexModel;
import pl.siarko.sketch.kinematics.gait.*;
import pl.siarko.sketch.render.RenderQueue;
import pl.siarko.sketch.ui.UiConfiguratorManager;
import pl.siarko.sketch.io.RobotLink;
import pl.siarko.sketch.kinematics.ServoTravel;
import pl.siarko.sketch.ui.configurators.ConnectionControls;
import pl.siarko.sketch.ui.configurators.GaitControls;
import pl.siarko.sketch.ui.configurators.ReplayControls;
import pl.siarko.sketch.ui.configurators.MovementControls;
import pl.siarko.sketch.ui.PlaneSelectionManager;
import pl.siarko.sketch.uiLib.GUI;
import pl.siarko.sketch.uiLib.element.*;
import pl.siarko.sketch.util.Camera;
import processing.core.PApplet;
import processing.core.PVector;
import pl.siarko.sketch.models.Environment;


public class Hex extends PApplet {


    public static final ObjectManager objectManager = ObjectManager.getInstance();

    @AutoDependency
    GaitController gaitController;

    @AutoDependency
    Environment environment;

    @AutoDependency
    HexModel hexModel;

    @AutoDependency
    Serial serialConnection;
    @AutoDependency
    Websocket websocketConnection;

    @AutoDependency
    Camera camera;

    @AutoDependency
    ConnectionManager connectionManager;

    @AutoDependency
    Gamepad gamepad;

    @AutoDependency
    PlaneSelectionManager planeSelectionManager;

    @AutoDependency
    RenderQueue renderQueue;

    @AutoDependency
    MovementController movementController;

    @AutoDependency
    MouseEventManager mouseEventManager;
    @AutoDependency
    KeyEventManager keyEventManager;
    @AutoDependency
    UiConfiguratorManager uiConfiguratorManager;
    @AutoDependency
    MovementControls uiMovementControls;
    @AutoDependency
    GaitControls uiGaitControls;
    @AutoDependency
    ConnectionControls uiConnectionControls;
    @AutoDependency
    ReplayControls uiReplayControls;
    @AutoDependency
    RobotLink robotLink;
    /** The robot's servoLimits last given to ServoTravel (a new array = new values) */
    private float[][] appliedLimits;

    GUI gui;
    /** The control port for automated tests (-Dsim.control=PORT), null when off */
    private SimControl control;

    public Hex(){
        gui = GUI.loadFromUrl(this, Hex.class.getResource("/assets/gui/gui.xml"));
        // uiLib's hover overlay (element tree + styles) - a help while building the GUI, true to bring it back
        gui.getDebugOverlay().setEnabled(false);

        objectManager.bindObject(PApplet.class, this);
        objectManager.bindObject(GUI.class, gui);
    }

    public void settings(){
        size(1200, 800, P3D);
        smooth(5);

        gaitController.registerGait(ManualControlGait.class);
        gaitController.registerGait(FreeGait.class);
        gaitController.registerGait(RobotGait.class);
        gaitController.registerGait(ReplayGait.class);
        gaitController.setActiveGait(GaitController.GAIT_ID.FREE);

        serialConnection.setJsonDataPrefix(Config.JSON_DATA_PREFIX);
        this.connectionManager.addConnectionMethod(Serial.CONNECTION_ID,serialConnection);
        this.connectionManager.addConnectionMethod(Websocket.CONNECTION_ID,websocketConnection);

        mouseEventManager.addHandler(gui);
        mouseEventManager.addHandler(planeSelectionManager);
        mouseEventManager.addHandler(camera);
        keyEventManager.addHandler(gui);
        keyEventManager.addHandler(planeSelectionManager);
        // R: like the STAND UP / LIE DOWN button
        keyEventManager.addHandler(event -> {
            if (event.getAction() != processing.event.KeyEvent.PRESS || Character.toLowerCase(event.getKey()) != 'r') {
                return false;
            }
            uiConnectionControls.togglePosture();
            return true;
        });

    }

    @Override
    public void setup() {
        camera.initialize();

        hexModel.loadModels();
        movementController.loadModels();

        camera.setPitch(PApplet.radians(30));
        camera.setYaw(PApplet.radians(45));
        camera.translate(0,0,300);

        objectManager.bindObject(Camera.class, camera);

        this.renderQueue.addJob(this.hexModel);
        this.renderQueue.addJob(planeSelectionManager);

        this.uiConfiguratorManager.configure();
        control = SimControl.startIfRequested(this);

        lights();
    }

    public void draw(){
        if (control != null) {
            control.beforeFrame();
        }

        translate(camera.getTranslation().x,camera.getTranslation().y, camera.getTranslation().z);
        camera.update();
        rotateX(radians(-90));
        // Processing's axes are left-handed (y down), the robot's right-handed (x right, y forward, z up):
        // without this flip the simulator was the robot's mirror image (its right legs drawn on the left)
        scale(1, -1, 1);
        // Follow the robot when a gait moves its body
        PVector focus = hexModel.getCameraFocus();
        translate(-focus.x, -focus.y, 0);
        this.environment.render(this);

        gamepad.checkEvents();
        uiMovementControls.updateGamePadCamera(camera);

        Joystick joyLeft = (Joystick)gui.getById("joyLeft");
        Joystick joyRight = (Joystick)gui.getById("joyRight");

        // the robot's mapping (firmware GaitDriver, web app): left = forward/back + turn, right = sideways + height;
        // stick mode TILT: the right stick's deflection is the body's tilt (right = the right side down,
        // forward = the front down) instead of sideways + height; the left stick walks and turns as always
        // dancing (four legs): the right stick always tilts, no walking (FreeGait / the robot ignore the sticks' walk)
        boolean dancing = gaitController.getGaitById(GaitController.GAIT_ID.FREE) instanceof FreeGait danceGait
                && danceGait.isDancing();
        boolean tilt = uiMovementControls.isTiltMode() || dancing;
        hexModel.setMoveDirection(new PVector(
                tilt ? 0 : joyRight.getValueX(),
                joyLeft.getValueY(),
                tilt ? 0 : joyRight.getValueY()
        ));
        hexModel.setRotation(-joyLeft.getValueX() / 100);
        if (gaitController.getGaitById(GaitController.GAIT_ID.FREE) instanceof FreeGait freeGait) {
            float max = freeGait.getPlanner().getConfig().maxTilt;
            freeGait.getPlanner().setBodyTilt(tilt ? joyRight.getValueX() / 100 * max : 0,
                    tilt ? -joyRight.getValueY() / 100 * max : 0);
        }
        robotLink.setTilt(tilt);
        // the robot's mapping, like the web app: left = forward/back + turn, right = sideways + height
        if (uiGaitControls.getMode() == GaitControls.Mode.BLACKBOX) {
            robotLink.setSticks(0, 0, 0, 0);   // watching a recording - the robot stays where it is
        } else {
            robotLink.setSticks(joyLeft.getValueX(), joyLeft.getValueY(), joyRight.getValueX(), joyRight.getValueY());
        }

        // the robot's servo travel while connected (and known), the simulator's model otherwise
        float[][] robotLimits = robotLink.isConnected() ? robotLink.getServoLimits() : null;
        if (robotLimits != null && robotLimits != appliedLimits) {
            ServoTravel.get().setFromRobot(robotLimits);
        } else if (robotLimits == null && ServoTravel.get().isFromRobot()) {
            ServoTravel.get().useModel();
        }
        appliedLimits = robotLimits;

        // connected: always the robot's own data (its telemetry), never the local planner
        // (except the black box mode: recordings, also while connected)
        GaitController.GAIT_ID selected = uiGaitControls.getSelectedGait();
        GaitController.GAIT_ID shown = robotLink.isConnected() && selected != GaitController.GAIT_ID.REPLAY
                ? GaitController.GAIT_ID.ROBOT : selected;
        if (gaitController.getActiveGait().getId() != shown) {
            if (shown == GaitController.GAIT_ID.ROBOT
                    && gaitController.getGaitById(GaitController.GAIT_ID.ROBOT) instanceof RobotGait robotGait) {
                robotGait.resync();
            }
            gaitController.setActiveGait(shown);
        }
        if (shown != GaitController.GAIT_ID.ROBOT) {
            robotLink.discardSamples();   // nothing plays them
        }
        // manual: the left stick moves the selected foot in the body's horizontal plane, the right one up / down
        uiGaitControls.updateManual(joyLeft.getValueX(), joyLeft.getValueY(), joyRight.getValueY());
        hexModel.updatePosition();
        this.renderQueue.dispatch();
        uiGaitControls.update();
        uiConnectionControls.update();
        uiReplayControls.update();
        gui.draw();
        if (control != null) {
            control.afterFrame();
        }
    }

    @Override
    public void stop() {
        connectionManager.close();
        super.stop();
    }

}
