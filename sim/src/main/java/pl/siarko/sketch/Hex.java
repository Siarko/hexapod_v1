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
import pl.siarko.sketch.ui.ViewState;
import pl.siarko.sketch.ui.configurators.ConnectionControls;
import pl.siarko.sketch.ui.configurators.GaitControls;
import pl.siarko.sketch.ui.configurators.ReplayControls;
import pl.siarko.sketch.ui.configurators.StatsControls;
import pl.siarko.sketch.ui.configurators.LogControls;
import pl.siarko.sketch.ui.configurators.SettingsControls;
import pl.siarko.sketch.ui.configurators.MovementControls;
import pl.siarko.sketch.ui.PlaneSelectionManager;
import pl.siarko.sketch.uiLib.GUI;
import pl.siarko.sketch.uiLib.element.*;
import pl.siarko.sketch.util.Camera;
import processing.core.PApplet;
import processing.core.PGraphics;
import processing.core.PVector;
import pl.siarko.sketch.io.BlackboxFile;
import pl.siarko.sketch.kinematics.gait.ReplayGait;
import pl.siarko.sketch.models.Environment;


public class Hex extends PApplet {


    private static final ObjectManager objectManager = ObjectManager.getInstance();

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
    StatsControls uiStatsControls;
    @AutoDependency
    LogControls uiLogControls;
    @AutoDependency
    SettingsControls uiSettingsControls;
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

    /** The window's title - a tiling compositor's window rules match it (NEWT sets no WM_CLASS) */
    public static final String WINDOW_TITLE = "Hexapod simulator";

    @Override
    public void setup() {
        // resizable: without it the window announces min = max = 1200 x 800 - Hyprland (XWayland) can't resize it,
        // and once floating it can't go back into the tiles (user, 2026-10-25)
        surface.setResizable(true);
        surface.setTitle(WINDOW_TITLE);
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
        gui.getById(Checkbox.class, "schematic").setOnChange(event ->
                hexModel.setSchematic(((Checkbox) event.getInitiator()).isChecked()));
        control = SimControl.startIfRequested(this);

        lights();
    }

    public void draw(){
        if (control != null) {
            control.beforeFrame();
        }
        simulate();
        drawScene(true);
        if (control != null) {
            control.afterFrame();
        }
    }

    /** One frame of time: input, the gaits move on, the panels follow */
    private void simulate() {
        gamepad.checkEvents();
        uiMovementControls.updateGamePadCamera(camera);
        Joystick joyLeft = (Joystick)gui.getById("joyLeft");
        Joystick joyRight = (Joystick)gui.getById("joyRight");
        ViewState view = uiGaitControls.getView();
        applySticks(joyLeft, joyRight, view);
        applyServoTravel();
        showGait(view);
        // manual: the left stick moves the selected foot in the body's horizontal plane, the right one up / down
        uiGaitControls.updateManual(joyLeft.getValueX(), joyLeft.getValueY(), joyRight.getValueY());

        showViewSource(view);

        hexModel.updatePosition();
        uiGaitControls.update();
        uiConnectionControls.update();
        uiReplayControls.update();
        uiStatsControls.update();
        uiLogControls.update();
        uiSettingsControls.update();
    }

    private String shownSource = "";

    /** The label at the top edge: what the 3D view shows (set when it changes) */
    private void showViewSource(ViewState view) {
        String text = view.describeShown(uiConnectionControls.describeLink(), robotLink.isControlling(),
                uiReplayControls.recordingName());
        String idle = robotLink.isConnected() && view.robotFollowsMode() ? robotLink.describeIdle() : "";
        if (!idle.isEmpty()) {
            text += " - " + idle;
        }
        String mismatch = robotLink.getProtocolMismatch();
        if (!mismatch.isEmpty()) {
            text += " - " + mismatch;
        }
        if (!text.equals(shownSource)) {
            shownSource = text;
            ((Label) gui.getById("viewSource")).set(text);
        }
    }

    /** The picture of the current state - no time passes (drawn again into a file by renderTo) */
    private void drawScene(boolean withGui) {
        applyCamera();
        this.environment.render(this);
        this.renderQueue.dispatch();
        if (withGui) {
            gui.draw();
        }
    }

    /**
     * The scene as it is now (no panels) into a PNG of any size (testing: simctl.py render). The applet's drawing goes
     * through its PGraphics `g`: an offscreen one takes its place for one drawScene. No text there - Processing finds
     * the fonts through parent.g, the offscreen one during the swap (the panels failed: fontMap null).
     */
    void renderTo(String path, int w, int h, boolean schematic) {
        PGraphics image = createGraphics(w, h, P3D);
        PGraphics window = g;
        int windowWidth = width, windowHeight = height;
        // the same framing as the window, scaled to the picture's height (the field of view is vertical): the eye stays
        // as far from the robot - Camera puts it at focusDist (from the shorter side) minus the shift towards the robot
        PVector shift = camera.getTranslation().copy();
        float tan = (float) Math.tan(Math.toRadians(camera.getFOV()) / 2);
        float focusWindow = Math.min(windowWidth, windowHeight) / 2f / tan, focusImage = Math.min(w, h) / 2f / tan;
        float k = (float) h / windowHeight;
        camera.setTranslation(shift.x * k, shift.y * k, shift.z + focusImage - focusWindow);
        image.beginDraw();
        g = image;
        width = w;
        height = h;
        boolean wasSchematic = hexModel.isSchematic();
        hexModel.setSchematic(wasSchematic || schematic);
        try {
            camera.applyProjection();   // before drawScene's translation (camera() resets the matrix)
            drawScene(false);
        } finally {
            hexModel.setSchematic(wasSchematic);
            // the window's g back before endDraw: an offscreen PGraphicsOpenGL reaches the framebuffer stack through
            // parent.g (endDraw with the swap still in place: "popFramebuffer call is unbalanced", an NPE)
            g = window;
            width = windowWidth;
            height = windowHeight;
            camera.setTranslation(shift.x, shift.y, shift.z);
            image.endDraw();
            camera.applyProjection();   // the window's again
        }
        image.save(path);
    }

    /** The camera, in the robot's frame, following the body when a gait moves it */
    private void applyCamera() {
        translate(camera.getTranslation().x,camera.getTranslation().y, camera.getTranslation().z);
        camera.update();
        rotateX(radians(-90));
        // Processing's axes are left-handed (y down), the robot's right-handed (x right, y forward, z up):
        // without this flip the simulator was the robot's mirror image (its right legs drawn on the left)
        scale(1, -1, 1);
        PVector focus = hexModel.getCameraFocus();
        translate(-focus.x, -focus.y, 0);
    }

    /**
     * The on-screen sticks to the local Free gait and to the robot, both mapping them as the firmware does (StickCommand:
     * left = forward/back + turn, right = sideways + height; stick mode TILT: the right stick tilts the body; dancing on
     * four legs: the right stick always tilts, no walking)
     */
    private void applySticks(Joystick joyLeft, Joystick joyRight, ViewState view) {
        // Blackbox: the joysticks show the recording's sticks (read only - GaitControls); nothing drives the local
        // gait or the robot. Back from it: centred
        if (view.isReplay()) {
            BlackboxFile.Tick t = ((ReplayGait) gaitController.getGaitById(GaitController.GAIT_ID.REPLAY)).currentTick();
            joyLeft.setValues(new PVector(t != null ? t.sticks[0] : 0, t != null ? t.sticks[1] : 0));
            joyRight.setValues(new PVector(t != null ? t.sticks[2] : 0, t != null ? t.sticks[3] : 0));
            uiMovementControls.showTiltMode(t != null && (t.flags2 & BlackboxFile.FLAG2_TILT) != 0);
            replayingSticks = true;
            if (gaitController.getGaitById(GaitController.GAIT_ID.FREE) instanceof FreeGait freeGait) {
                freeGait.setSticks(0, 0, 0, 0, uiMovementControls.isTiltMode());
            }
            robotLink.setSticks(0, 0, 0, 0);   // watching a recording - the robot stays where it is
            return;
        }
        if (replayingSticks) {
            replayingSticks = false;
            joyLeft.setValues(new PVector(0, 0));
            joyRight.setValues(new PVector(0, 0));
            uiMovementControls.showTiltMode(uiMovementControls.isTiltMode());
        }
        boolean dancing = gaitController.getGaitById(GaitController.GAIT_ID.FREE) instanceof FreeGait danceGait
                && danceGait.isDancing();
        boolean tilt = uiMovementControls.isTiltMode() || dancing;
        hexModel.setMoveDirection(new PVector(tilt ? 0 : joyRight.getValueX(), joyLeft.getValueY(),
                tilt ? 0 : joyRight.getValueY()));   // the arrow above the model
        if (gaitController.getGaitById(GaitController.GAIT_ID.FREE) instanceof FreeGait freeGait) {
            freeGait.setSticks(joyLeft.getValueX(), joyLeft.getValueY(), joyRight.getValueX(), joyRight.getValueY(),
                    uiMovementControls.isTiltMode());
        }
        robotLink.setTilt(tilt);
        robotLink.setSticks(joyLeft.getValueX(), joyLeft.getValueY(), joyRight.getValueX(), joyRight.getValueY());
    }

    /** The joysticks show a recording's sticks (centred again when it ends) */
    private boolean replayingSticks = false;

    /** The robot's servo travel while connected (and known), the simulator's model otherwise */
    private void applyServoTravel() {
        float[][] robotLimits = robotLink.isConnected() ? robotLink.getServoLimits() : null;
        if (robotLimits != null && robotLimits != appliedLimits) {
            ServoTravel.get().setFromRobot(robotLimits);
        } else if (robotLimits == null && ServoTravel.get().isFromRobot()) {
            ServoTravel.get().useModel();
        }
        appliedLimits = robotLimits;
    }

    /**
     * The gait drawn (ViewState): connected always the robot's own data (its telemetry), never the local planner -
     * except the black box mode (recordings, also while connected)
     */
    private void showGait(ViewState view) {
        GaitController.GAIT_ID shown = view.shownGait();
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
    }

    @Override
    public void stop() {
        connectionManager.close();
        super.stop();
    }

}
