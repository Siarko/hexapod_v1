package pl.siarko.sketch.ui.configurators;

import java.util.List;

import pl.siarko.sketch.uiLib.element.Element;

import pl.siarko.sketch.ui.ViewState;
import pl.siarko.sketch.kinematics.ServoTravel;
import pl.siarko.robot.JointLimits;
import pl.siarko.di.AutoDependency;
import pl.siarko.robot.RobotGeometry;
import pl.siarko.sketch.Config;
import pl.siarko.sketch.io.RobotLink;
import pl.siarko.sketch.kinematics.gait.*;
import pl.siarko.sketch.ui.PlaneSelectionManager;
import pl.siarko.sketch.uiLib.GUI;
import pl.siarko.sketch.uiLib.container.FlatContainer;
import pl.siarko.sketch.uiLib.element.*;
import pl.siarko.sketch.uiLib.io.event.AbstractEventReceiverElement;
import pl.siarko.sketch.uiLib.io.event.ElementEvent;
import pl.siarko.sketch.uiLib.style.Margin;
import pl.siarko.sketch.uiLib.style.color.Text;
import pl.siarko.sketch.util.unit.Percent;
import pl.siarko.sketch.util.unit.Pixel;

public class GaitControls extends AbstractUiConfigurator{

    private final GUI gui;
    @AutoDependency
    private PlaneSelectionManager planeSelectionManager;
    /** The Walk section's rows (disabled while only watching the robot); LEVEL's: enabled only controlling it */
    private Element levelRow, quadrupedRow, danceRow, speedRow, stepRow;
    /** The joysticks, their Reset buttons and the right stick's mode (Walk only) */
    private List<Element> sticks = List.of();
    private Element stickModeButton;
    @AutoDependency
    private GaitController gaitController;
    @AutoDependency
    ManualControlGait manualControlGait;
    @AutoDependency
    private RobotLink robotLink;

    private Checkbox quadruped;
    @AutoDependency
    private RobotGait robotGait;
    /** The joint sliders (coxa, femur, tibia) and the ServoTravel version their ranges show */
    private Slider[] jointSliders;
    private int travelVersion = -1;

    public GaitControls(GUI gui){
        this.gui = gui;
    }

    @Override
    public void configure() {
        this.manualGaitControls = (FlatContainer) gui.getById("manualGaitControls");
        this.freeGaitControls = (FlatContainer) gui.getById("freeGaitControls");
        configureFreeGait();
        gui.getById(Checkbox.class, "showLimits").setOnChange(event -> {
            planeSelectionManager.setShowAllLimits(((Checkbox)event.getInitiator()).isChecked());
        });
        gui.getById(DropdownList.class, "modeSelect").onOptionSelect(event -> {
            DropdownListOption option = (DropdownListOption) event.getInitiator();
            selectMode(ViewState.Mode.valueOf(option.getValue()));
        });
        refresh();   // the panels for the mode selected at startup
        configureJointSliders();
        configureLegRadios((FlatContainer) gui.getById("legCheckboxes"));
    }

    /**
     * Manual: the selected leg's joints, degrees - coxa from the leg's mount direction, femur from level, tibia bend; each
     * slider spans that joint's servo travel (ServoTravel: the robot's while connected)
     */
    private void configureJointSliders() {
        Slider[] jointSliders = {gui.getById(Slider.class, "sliderX"), gui.getById(Slider.class, "sliderY"),
                gui.getById(Slider.class, "sliderZ")};
        for (int j = 0; j < 3; j++) {
            int joint = j;
            jointSliders[j].setMouseWheelResolution(1);
            jointSliders[j].setChangeHandler(event -> manualControlGait.setJoint(joint,
                    (float) Math.toRadians(jointSliders[joint].getValue()) + (joint == 0 ? coxaCenter() : 0)));
        }
        this.jointSliders = jointSliders;
        manualControlGait.onJointsChanged(this::updateJointSliders);
    }

    /** Manual: a radio button per leg (in its colour) picks the leg the sliders, sticks and mouse move */
    private void configureLegRadios(FlatContainer legControlCheckboxes) {
        for(int i = 0; i < RobotGeometry.LEG_COUNT; i++){
            FlatContainer legCheckbox = new FlatContainer();
            legCheckbox.setDirection(FlatContainer.HORIZONTAL);
            Radio radio = new Radio();
            radio.setAttribute("legId", String.valueOf(i));
            radio.setGroupName("legSelect");
            if(i == 0){
                radio.setChecked(true);
                manualControlGait.useLeg(i);
            }
            Label label = new Label();
            label.set("  Leg "+(i+1));
            label.getStyleContainer()
                    .set(new Text(Config.colors[i]));
            legCheckbox.add(radio, new Percent(10));
            legCheckbox.add(label);
            legCheckbox.getStyleContainer().set((new Margin()).setDown(5));
            legControlCheckboxes.add(legCheckbox, new Pixel(25));
        }
        gui.getById("mainView").addElementEventReceiver(Radio.class, Checkbox.EVENT.CHECK, new AbstractEventReceiverElement() {
            @Override
            public boolean receive(ElementEvent event) {
                Radio radio = (Radio) event.getEmitter();
                manualControlGait.useLeg(Integer.parseInt(radio.getAttribute("legId")));
                resetPlaneSelection();
                return false;
            }
        });
    }

    private FlatContainer manualGaitControls, freeGaitControls;
    /** The mode list (walking - the free gait, every leg by hand, black box recordings) and the connection -> what is
     * shown (Hex.draw, the panels, the other controls ask it) */
    private final ViewState view = new ViewState(() -> robotLink != null && robotLink.isConnected());

    /**
     * Walk / Manual: what is simulated, and connected + controlling also the robot's mode (walk / manual).
     * Blackbox: recordings (gait Replay) - the robot's mode stays as it is.
     */
    public void selectMode(ViewState.Mode selected) {
        if (selected == ViewState.Mode.MANUAL && !view.isManual()) {
            // from the legs as they are (connected: updateManual takes the robot's pose over)
            manualControlGait.startFromLegs(gaitController.getActiveGait().getBodyPose());
        }
        view.setMode(selected);
        robotLink.setFollowMode(view.robotFollowsMode());
        if (view.robotFollowsMode()) {
            robotLink.setManual(view.isManual());
        }
        refresh();
    }

    /**
     * The mode's own panel shown, the other modes' hidden (they never apply here - docs/simulator.md "What is shown");
     * the gait drawn follows (Hex.draw, every frame - view.shownGait)
     */
    private void refresh() {
        manualGaitControls.setActive(view.isManual());
        freeGaitControls.setActive(view.getMode() == ViewState.Mode.WALK);
    }

    /**
     * Every frame: what the mode shows but can't act now - disabled with the reason as its tooltip. Watching the robot
     * (connected, Control robot off) nothing commands it; LEVEL needs the robot's IMU; DANCE four legs
     */
    private void updateAvailability() {
        boolean watching = robotLink.isConnected() && !robotLink.isControlling();
        String control = watching ? ConnectionControls.CONTROL_FIRST : null;
        quadrupedRow.setDisabled(control);
        speedRow.setDisabled(control);
        stepRow.setDisabled(control);
        danceRow.setDisabled(control != null ? control
                : !quadruped.isChecked() ? "Dances on four legs - tick Four legs first" : null);
        levelRow.setDisabled(robotLink.isControlling() && robotLink.isConnected() ? null
                : "Levels with the robot's IMU - control the robot (Connect, Control robot); the local simulation has no IMU");
        manualGaitControls.setDisabled(control);
        // the sticks: a recording's (read only), the local gait's / the robot's, or nothing when only watching
        for (Element e : sticks) {
            e.setReadOnly(view.isReplay() ? "The recording's sticks at the playhead - read only (Blackbox)" : null);
            e.setDisabled(view.isReplay() ? null : control);
        }
        stickModeButton.setActive(view.getMode() != ViewState.Mode.MANUAL);
    }

    /** What is shown and done: the mode, the connection - see ViewState */
    public ViewState getView() {
        return view;
    }

    private float coxaCenter() {
        return RobotGeometry.LEGS[manualControlGait.getActiveLegId()].coxaCenter;
    }


    /**
     * Every frame while Manual is picked: the sticks move the selected foot; connected and controlling, the
     * angles go to the robot - only after they were taken over from the robot holding its legs (never
     * angles the simulator made up while the robot was elsewhere).
     */
    public void updateManual(float leftX, float leftY, float rightY) {
        if (!view.isManual()) {
            return;
        }
        manualControlGait.setSticks(leftX, leftY, rightY);
        if (robotLink.isConnected()) {
            if (!robotLink.getMode().equals("manual")) {
                robotLink.setManualReady(false);   // the robot left manual mode (menu, walk on the board)
            }
            if (!robotLink.isManualReady()) {
                if (robotLink.isControlling() && robotLink.isRobotHolding()
                        && robotGait.getLastDriven() == (1 << RobotGeometry.LEG_COUNT) - 1) {
                    manualControlGait.startFrom(robotGait.getCommanded(), robotGait.getBodyPose());
                    robotLink.setManualPose(manualControlGait.getJoints());
                    robotLink.setManualReady(true);
                }
                return;
            }
            manualControlGait.update();   // not drawn (the robot is) - the sticks still move the angles
        }
        robotLink.setManualPose(manualControlGait.getJoints());
    }

    private FreeGait freeGait() {
        return (FreeGait) gaitController.getGaitById(GaitController.GAIT_ID.FREE);
    }

    /** Servo model on/off, speed and step height sliders of the free gait */
    private void configureFreeGait() {
        FreeGait gait = freeGait();
        Checkbox servoModel = gui.getById(Checkbox.class, "servoModel");
        servoModel.setChecked(gait.isShowServoModel());
        servoModel.setOnChange(event -> gait.setShowServoModel(((Checkbox) event.getInitiator()).isChecked()));
        // the front legs up, walking on four: the local gait and the robot (sent while controlling it)
        quadruped = gui.getById(Checkbox.class, "quadruped");
        quadruped.setChecked(gait.getPlanner().isQuadrupedWanted());
        quadruped.setOnChange(event -> {
            boolean on = ((Checkbox) event.getInitiator()).isChecked();
            gait.getPlanner().setQuadruped(on);
            robotLink.setQuadruped(on);
        });
        // LEVEL: the robot's IMU keeps its body level (the local simulation has no IMU - the robot only)
        Checkbox level = gui.getById(Checkbox.class, "level");
        levelRow = gui.getById("levelRow");
        quadrupedRow = gui.getById("quadrupedRow");
        danceRow = gui.getById("danceRow");
        speedRow = gui.getById("speedRow");
        stepRow = gui.getById("stepRow");
        sticks = List.of(gui.getById("joyLeft"), gui.getById("joyRight"), gui.getById("resetLeftJoystick"),
                gui.getById("resetRightJoystick"), gui.getById("stickModeBtn"));
        stickModeButton = gui.getById("stickModeBtn");
        level.setOnChange(event -> robotLink.setLevel(((Checkbox) event.getInitiator()).isChecked()));
        // dance on four legs: the claws and the body to the tempo, the right stick tilts (the robot too)
        Checkbox dance = gui.getById(Checkbox.class, "dance");
        dance.setOnChange(event -> {
            boolean on = ((Checkbox) event.getInitiator()).isChecked();
            gait.setDance(on);
            robotLink.setDance(on);
        });
        Slider tempo = gui.getById(Slider.class, "tempoSlider");
        tempo.setValue(gait.getTempo());
        tempo.setChangeHandler(event -> {
            gait.setTempo(tempo.getValue());
            robotLink.setTempo(tempo.getValue());
        });
        robotLink.setTempo(tempo.getValue());

        Slider speed = gui.getById(Slider.class, "speedSlider");
        speed.setMouseWheelResolution(10);
        speed.setValue(gait.getMaxSpeed());
        speed.setChangeHandler(event -> {
            gait.setMaxSpeed(speed.getValue());
            robotLink.setMaxSpeed(speed.getValue());
        });
        robotLink.setMaxSpeed(speed.getValue());

        Slider step = gui.getById(Slider.class, "stepSlider");
        step.setValue(gait.getPlanner().getConfig().stepHeight);
        step.setChangeHandler(event -> {
            gait.getPlanner().getConfig().stepHeight = step.getValue();
            robotLink.setStepHeight(step.getValue());
        });
        robotLink.setStepHeight(step.getValue());

    }

    /** Every frame: the servo model statistics (refreshed a few times a second - readable) */
    /** The joint sliders: the selected leg's angles, each over that joint's servo travel */
    private void updateJointSliders() {
        travelVersion = ServoTravel.get().getVersion();
        JointLimits limits = ServoTravel.get().of(manualControlGait.getActiveLegId());
        for (int j = 0; j < 3; j++) {
            float offset = j == 0 ? coxaCenter() : 0;
            jointSliders[j].setMinValue((float) Math.toDegrees(limits.center[j] - limits.half[j] - offset))
                    .setMaxValue((float) Math.toDegrees(limits.center[j] + limits.half[j] - offset));
            jointSliders[j].setValue((float) Math.toDegrees(manualControlGait.getJoint(j) - offset));
        }
    }

    public void update() {
        if (levelRow != null) {
            updateAvailability();
        }
        // the servo travel changed (connected to the robot / back to the model): the joint sliders' ranges
        if (jointSliders != null && travelVersion != ServoTravel.get().getVersion()) {
            updateJointSliders();
        }
        // controlling the robot: the checkbox shows what is sent (taken over from the robot when control starts)
        if (quadruped != null && robotLink.isControlling() && quadruped.isChecked() != robotLink.isQuadruped()) {
            quadruped.setChecked(robotLink.isQuadruped());
        }
    }

    private void resetPlaneSelection(){
        planeSelectionManager.setTarget(manualControlGait.getActiveLeg().getTarget());
    }

}
