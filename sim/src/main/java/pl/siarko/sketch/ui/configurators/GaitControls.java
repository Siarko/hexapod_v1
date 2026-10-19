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
    private Label servoLag, servoStep, servoLanding;
    /** The gait picked in the list (connected, the robot is drawn whatever it is) */
    private GaitController.GAIT_ID selectedGait = GaitController.GAIT_ID.FREE;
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
        gui.getById(DropdownList.class, "gaitSelect").onOptionSelect(event -> {
            DropdownListOption list = (DropdownListOption) event.getInitiator();
            selectGait(GaitController.GAIT_ID.valueOf(list.getValue()));
        });
        // Initial state for the gait selected at startup
        IGait initialGait = gaitController.getActiveGait();
        manualGaitControls.setActive(initialGait.getId().equals(GaitController.GAIT_ID.MANUAL));
        freeGaitControls.setActive(usesFreeGaitControls(initialGait.getId()));
        parableSizeControls.setActive(initialGait.usesParableWalk());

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

    /** The gait list: what is simulated, and connected + controlling: Free = the robot walks, Manual = manual mode */
    public void selectGait(GaitController.GAIT_ID selectedOption) {
        if (selectedOption == GaitController.GAIT_ID.MANUAL && selectedGait != GaitController.GAIT_ID.MANUAL) {
            // from the legs as they are (connected: updateManual takes the robot's pose over)
            manualControlGait.startFromLegs(gaitController.getActiveGait().getBodyPose());
        }
        selectedGait = selectedOption;
        robotLink.setManual(selectedOption == GaitController.GAIT_ID.MANUAL);
        if (!robotLink.isConnected()) {
            gaitController.setActiveGait(selectedOption);
        }
        IGait gait = gaitController.getGaitById(selectedOption);
        manualGaitControls.setActive(selectedOption.equals(GaitController.GAIT_ID.MANUAL));
        freeGaitControls.setActive(usesFreeGaitControls(selectedOption));
        parableSizeControls.setActive(gait.usesParableWalk());
    }

    private float coxaCenter() {
        return RobotGeometry.LEGS[manualControlGait.getActiveLegId()].coxaCenter;
    }

    public GaitController.GAIT_ID getSelectedGait() {
        return selectedGait;
    }

    /**
     * Every frame while Manual is picked: the sticks move the selected foot; connected and controlling, the
     * angles go to the robot - only after they were taken over from the robot holding its legs (never
     * angles the simulator made up while the robot was elsewhere).
     */
    public void updateManual(float leftX, float leftY, float rightY) {
        if (selectedGait != GaitController.GAIT_ID.MANUAL) {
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

    /** The free gait and the robot: servo model, speed and step height */
    private static boolean usesFreeGaitControls(GaitController.GAIT_ID id) {
        return id == GaitController.GAIT_ID.FREE || id == GaitController.GAIT_ID.ROBOT;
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
    }

    /** Every frame: the servo model statistics (refreshed a few times a second - readable) */
    public void update() {
        if (--framesToStats > 0 || servoLag == null) {
            return;
        }
        framesToStats = 15;
        IGait active = gaitController.getActiveGait();
        ServoMonitor servos = active instanceof RobotGait robot ? robot.getServos() : freeGait().getServos();
        String[] lines = servos.describe().split("\n");
        servoLag.set(lines[0]);
        servoStep.set(lines[1]);
        servoLanding.set(lines[2]);
    }

    private void resetPlaneSelection(){
        ManualControlGait gait = (ManualControlGait) GaitController.getInstance().getGaitById(GaitController.GAIT_ID.MANUAL);
        planeSelectionManager.setTarget(gait.getActiveLeg().getTarget());
    }

    public boolean isShowAllLegLimits() {
        return showAllLegLimits;
    }
}
