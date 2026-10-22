package pl.siarko.sketch.ui.configurators;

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
    @AutoDependency
    private GaitController gaitController;
    @AutoDependency
    ManualControlGait manualControlGait;
    @AutoDependency
    private RobotLink robotLink;

    private boolean showAllLegLimits = false;
    private Label servoLag, servoStep, servoLanding, servoLoad;
    private Checkbox quadruped;
    /** Mode list: walking (a gait from the gait list), every leg by hand, black box recordings */
    public enum Mode { WALK, MANUAL, BLACKBOX }

    private Mode mode = Mode.WALK;
    /** The gait list (walk mode) */
    private GaitController.GAIT_ID walkGait = GaitController.GAIT_ID.FREE;
    private FlatContainer gaitRow;
    @AutoDependency
    private RobotGait robotGait;
    private int framesToStats = 0;

    public GaitControls(GUI gui){
        this.gui = gui;
    }

    @Override
    public void configure() {
        FlatContainer manualGaitControls = (FlatContainer) gui.getById("manualGaitControls");
        FlatContainer parableSizeControls = (FlatContainer) gui.getById("parableSizeControls");
        FlatContainer legControlCheckboxes = (FlatContainer) gui.getById("legCheckboxes");
        FlatContainer freeGaitControls = (FlatContainer) gui.getById("freeGaitControls");
        configureFreeGait();

        gui.getById(Checkbox.class, "showLimits").setOnChange(event -> {
            showAllLegLimits = ((Checkbox)event.getInitiator()).isChecked();
        });

        Slider sliderX = gui.getById(Slider.class, "sliderX");
        Slider sliderY = gui.getById(Slider.class, "sliderY");
        Slider sliderZ = gui.getById(Slider.class, "sliderZ");

        this.manualGaitControls = manualGaitControls;
        this.freeGaitControls = freeGaitControls;
        this.parableSizeControls = parableSizeControls;
        this.gaitRow = (FlatContainer) gui.getById("gaitRow");
        gui.getById(DropdownList.class, "modeSelect").onOptionSelect(event -> {
            DropdownListOption option = (DropdownListOption) event.getInitiator();
            selectMode(Mode.valueOf(option.getValue()));
        });
        gui.getById(DropdownList.class, "gaitSelect").onOptionSelect(event -> {
            DropdownListOption option = (DropdownListOption) event.getInitiator();
            selectWalkGait(GaitController.GAIT_ID.valueOf(option.getValue()));
        });
        refresh();   // the panels for the mode and gait selected at startup

        // the selected leg's joints, degrees: coxa from the leg's mount direction, femur from level, tibia bend
        float half = (float) Math.toDegrees(RobotGeometry.SERVO_RANGE / 2);
        Slider[] jointSliders = {sliderX, sliderY, sliderZ};
        float[] mins = {-half, -half, (float) Math.toDegrees(RobotGeometry.TIBIA_ANGLE_OFFSET) - half};
        for (int j = 0; j < 3; j++) {
            int joint = j;
            jointSliders[j].setMinValue(mins[j]).setMaxValue(mins[j] + 2 * half).setMouseWheelResolution(1);
            jointSliders[j].setChangeHandler(event -> manualControlGait.setJoint(joint,
                    (float) Math.toRadians(jointSliders[joint].getValue()) + (joint == 0 ? coxaCenter() : 0)));
        }
        manualControlGait.onJointsChanged(() -> {
            for (int j = 0; j < 3; j++) {
                jointSliders[j].setValue((float) Math.toDegrees(manualControlGait.getJoint(j) - (j == 0 ? coxaCenter() : 0)));
            }
        });

        Input parableSizeInput = gui.getById(Input.class, "parableSize");
        parableSizeInput.addElementEventReceiver(Input.class, Input.EVENT.TEXT_UPDATE, new AbstractEventReceiverElement() {
            @Override
            public boolean receive(ElementEvent event) {
                String v = ((Input)event.getEmitter()).get();
                int value = Integer.parseInt(v.length() > 0 ? v : "0");
                MovementService.setParableHeight(value);
                return false;
            }
        });
        MovementService.setParableHeight(Float.parseFloat(parableSizeInput.get()));


        for(int i = 0; i < RobotGeometry.LEG_COUNT; i++){
            FlatContainer legCheckbox = new FlatContainer();
            legCheckbox.setDirection(FlatContainer.HORIZONTAL);
            Radio radio = new Radio();
            radio.setAttribute("legId", String.valueOf(i));
            radio.setGroupName("legSelect");
            if(i == 0){
                radio.setChecked(true);
                ((ManualControlGait) GaitController.getInstance().getGaitById(GaitController.GAIT_ID.MANUAL)).useLeg(i);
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
                int legId = Integer.parseInt(radio.getAttribute("legId"));
                ManualControlGait gait = (ManualControlGait) GaitController.getInstance().getGaitById(GaitController.GAIT_ID.MANUAL);
                gait.useLeg(legId);
                resetPlaneSelection();
                return false;
            }
        });

    }

    private FlatContainer manualGaitControls, freeGaitControls, parableSizeControls;

    /**
     * Walk / Manual: what is simulated, and connected + controlling also the robot's mode (walk / manual).
     * Blackbox: recordings (gait Replay) - the robot's mode stays as it is.
     */
    public void selectMode(Mode selected) {
        if (selected == Mode.MANUAL && mode != Mode.MANUAL) {
            // from the legs as they are (connected: updateManual takes the robot's pose over)
            manualControlGait.startFromLegs(gaitController.getActiveGait().getBodyPose());
        }
        mode = selected;
        robotLink.setFollowMode(selected != Mode.BLACKBOX);
        if (selected != Mode.BLACKBOX) {
            robotLink.setManual(selected == Mode.MANUAL);
        }
        refresh();
    }

    /** The gait list (walk mode) */
    public void selectWalkGait(GaitController.GAIT_ID gait) {
        walkGait = gait;
        refresh();
    }

    private void refresh() {
        GaitController.GAIT_ID selected = getSelectedGait();
        if (!robotLink.isConnected() || selected == GaitController.GAIT_ID.REPLAY) {
            gaitController.setActiveGait(selected);
        }
        gaitRow.setActive(mode == Mode.WALK);
        manualGaitControls.setActive(mode == Mode.MANUAL);
        freeGaitControls.setActive(mode == Mode.WALK && walkGait == GaitController.GAIT_ID.FREE);
        parableSizeControls.setActive(mode == Mode.WALK && gaitController.getGaitById(walkGait).usesParableWalk());
    }

    public Mode getMode() {
        return mode;
    }

    private float coxaCenter() {
        return RobotGeometry.LEGS[manualControlGait.getActiveLegId()].coxaCenter;
    }

    /** What the lists picked: the walk gait, MANUAL or REPLAY (connected, the robot is drawn instead - not REPLAY) */
    public GaitController.GAIT_ID getSelectedGait() {
        return switch (mode) {
            case MANUAL -> GaitController.GAIT_ID.MANUAL;
            case BLACKBOX -> GaitController.GAIT_ID.REPLAY;
            default -> walkGait;
        };
    }

    /**
     * Every frame while Manual is picked: the sticks move the selected foot; connected and controlling, the
     * angles go to the robot - only after they were taken over from the robot holding its legs (never
     * angles the simulator made up while the robot was elsewhere).
     */
    public void updateManual(float leftX, float leftY, float rightY) {
        if (mode != Mode.MANUAL) {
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
        step.setValue(gait.getPlanner().getStepHeight());
        step.setChangeHandler(event -> {
            gait.getPlanner().setStepHeight(step.getValue());
            robotLink.setStepHeight(step.getValue());
        });
        robotLink.setStepHeight(step.getValue());

        servoLag = gui.getById(Label.class, "servoLag");
        servoStep = gui.getById(Label.class, "servoStep");
        servoLanding = gui.getById(Label.class, "servoLanding");
        servoLoad = gui.getById(Label.class, "servoLoad");
    }

    /** Every frame: the servo model statistics (refreshed a few times a second - readable) */
    public void update() {
        // controlling the robot: the checkbox shows what is sent (taken over from the robot when control starts)
        if (quadruped != null && robotLink.isControlling() && quadruped.isChecked() != robotLink.isQuadruped()) {
            quadruped.setChecked(robotLink.isQuadruped());
        }
        if (--framesToStats > 0 || servoLag == null) {
            return;
        }
        framesToStats = 15;
        IGait active = gaitController.getActiveGait();
        ServoMonitor servos = active instanceof RobotGait robot ? robot.getServos()
                : active instanceof ReplayGait replay ? replay.getServos() : freeGait().getServos();
        String[] lines = servos.describe().split("\n");
        // the planner's speed governor (local free gait; the robot's is in the status line)
        float governor = active instanceof FreeGait free ? free.getPlanner().getGovernorScale() : 1;
        servoLag.set(lines[0] + (governor < 0.97f ? String.format(" | gov %.0f%%", governor * 100) : ""));
        servoStep.set(lines[1]);
        servoLanding.set(lines[2]);
        servoLoad.set(lines[3]);
    }

    private void resetPlaneSelection(){
        ManualControlGait gait = (ManualControlGait) GaitController.getInstance().getGaitById(GaitController.GAIT_ID.MANUAL);
        planeSelectionManager.setTarget(gait.getActiveLeg().getTarget());
    }

    public boolean isShowAllLegLimits() {
        return showAllLegLimits;
    }
}
