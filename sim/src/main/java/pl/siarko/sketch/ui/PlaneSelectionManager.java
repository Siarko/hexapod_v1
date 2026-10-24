package pl.siarko.sketch.ui;

import pl.siarko.di.AutoDependency;
import pl.siarko.robot.BodyPose;
import pl.siarko.robot.Frames;
import pl.siarko.robot.JointAngles;
import pl.siarko.robot.LegKinematics;
import pl.siarko.robot.LegMount;
import pl.siarko.robot.RobotGeometry;
import pl.siarko.sketch.ui.configurators.GaitControls;
import pl.siarko.sketch.io.KeyEventManager;
import pl.siarko.sketch.io.MouseEventManager;
import pl.siarko.sketch.io.handlers.IKeyEventHandler;
import pl.siarko.sketch.io.handlers.IMouseEventHandler;
import pl.siarko.sketch.kinematics.HexModel;
import pl.siarko.sketch.kinematics.gait.GaitController;
import pl.siarko.sketch.kinematics.gait.ManualControlGait;
import pl.siarko.sketch.models.HexLeg;
import pl.siarko.sketch.render.IRenderJob;
import pl.siarko.sketch.util.Camera;
import processing.core.PApplet;
import processing.core.PVector;
import processing.event.KeyEvent;
import processing.event.MouseEvent;



public class PlaneSelectionManager implements IRenderJob, IMouseEventHandler, IKeyEventHandler {

    private PApplet sketch;
    @AutoDependency
    private GaitController gaitController;
    @AutoDependency
    private ManualControlGait manualControlGait;
    @AutoDependency
    private GaitControls gaitControls;
    private boolean showAllLimits = false;

    /**
     * Position of horizontalPlane
     */
    private static final BodyPose ORIGIN = new BodyPose();
    private final JointAngles angles = new JointAngles();
    private final float[] point = new float[3];
    /**
     * Normal vector of horizontalPlane - pointing up
     */
    private final PVector floorNormal = new PVector(0, 0, 1);

    PVector floorTarget = null;

    private boolean verticalSelection = false, horizontalSelection = false;
    private final int markerLength = 30;

    /** Mouse events come through the MouseEventManager chain (after the GUI) - registered in Hex.setup */
    public PlaneSelectionManager(PApplet sketch) {
        this.sketch = sketch;
    }

    /**
     * The body as drawn now: the manual gait's pose offline, the robot's (telemetry) when connected. Clicks
     * are found in the world, then go through it to the leg frame - until 2026-10-19 the body was assumed at
     * the world origin without rotation (the old manual gait drew it there).
     */
    private BodyPose shownPose() {
        BodyPose pose = gaitController.getActiveGait().getDrawnPose();
        return pose != null ? pose : ORIGIN;
    }

    /** Manual control is picked (also connected - then the clicks move the robot's legs) */
    private boolean isManual() {
        return gaitControls.getView().isManual();
    }

    /** Foot of the selected leg in its leg frame, from the manual angles */
    private PVector currentTarget() {
        manualControlGait.getLeg(manualControlGait.getActiveLegId(), angles);
        LegKinematics.DEFAULT.forward(angles, point);
        return new PVector(point[0], point[1], point[2]);
    }

    /** World point -> the selected leg's frame */
    private PVector toLeg(PVector world) {
        Frames.worldToLeg(shownPose(), legMount(), world.x, world.y, world.z, point);
        return new PVector(point[0], point[1], point[2]);
    }

    private LegMount legMount() {
        return RobotGeometry.LEGS[manualControlGait.getActiveLegId()];
    }

    /** ALT + drag: on the vertical plane along the leg (through the coxa axis, turned like the leg) */
    private void verticalPlaneSelect() {
        BodyPose pose = shownPose();
        Frames.legToWorld(pose, legMount(), 0, 0, 0, point);
        PVector coxaAxis = new PVector(point[0], point[1], point[2]);
        manualControlGait.getLeg(manualControlGait.getActiveLegId(), angles);
        float heading = pose.yaw + legMount().frameAngle + angles.coxa;
        PVector normal = new PVector(-(float) Math.sin(heading), (float) Math.cos(heading), 0);
        PVector click = Camera.getUnProjectedPointOnPlane(sketch.mouseX, sketch.mouseY, coxaAxis, normal);
        PVector target = toLeg(click);
        if (manualControlGait.getActiveLeg().isInRangeOfMotion(target)) {
            floorTarget = target;
            this.updateGaitTarget();
        }
    }

    /** CTRL + drag: on the horizontal plane at the foot's height - the foot keeps its height */
    private void horizontalPlaneSelect() {
        if (floorTarget == null) {
            floorTarget = currentTarget();
        }
        BodyPose pose = shownPose();
        // the foot's height in the world (only the height matters for a horizontal plane)
        Frames.legToWorld(pose, legMount(), floorTarget.x, floorTarget.y, floorTarget.z, point);
        PVector plane = new PVector(0, 0, point[2]);
        PVector click = Camera.getUnProjectedPointOnPlane(sketch.mouseX, sketch.mouseY, plane, floorNormal);
        PVector target = toLeg(click);
        target.z = floorTarget.z;
        if (manualControlGait.getActiveLeg().isInRangeOfMotion(target)) {
            floorTarget = target;
            this.updateGaitTarget();
        }
    }

    private void updateGaitTarget() {
        manualControlGait.setTarget(this.floorTarget);
    }

    @Override
    public void render(PApplet sketch) {
        if (!isManual() || this.floorTarget == null) {
            return;
        }
        Frames.legToWorld(shownPose(), legMount(), floorTarget.x, floorTarget.y, floorTarget.z, point);
        sketch.push();
        sketch.translate(point[0], point[1], point[2]);
        sketch.strokeWeight(3);
        sketch.stroke(255, 0, 0);
        sketch.line(-markerLength, 0, 0, markerLength, 0, 0);
        sketch.stroke(0, 255, 0);
        sketch.line(0, -markerLength, 0, 0, markerLength, 0);
        sketch.stroke(0, 0, 255);
        sketch.line(0, 0, -markerLength, 0, 0, markerLength);
        sketch.pop();
    }

    @Override
    public Class<? extends IRenderJob>[] getRenderDependencies() {
        return new Class[]{HexModel.class};
    }

    /** The selected leg changed: its foot as the start of the selection */
    public void setTarget(PVector target) {
        this.floorTarget = target == null ? null : new PVector().set(target);
    }

    @Override
    public boolean keyEvent(KeyEvent event) {
        if (KeyEventManager.ACTION.DOWN.equals(event.getAction())) {
            if (KeyEventManager.KEY.CTRL.equals(event.getKeyCode())) {
                horizontalSelection = true;
            }
            if (KeyEventManager.KEY.ALT.equals(event.getKeyCode())) {
                verticalSelection = true;
            }
        }
        if (KeyEventManager.ACTION.UP.equals(event.getAction())) {
            if (KeyEventManager.KEY.CTRL.equals(event.getKeyCode())) {
                horizontalSelection = false;
            }
            if (KeyEventManager.KEY.ALT.equals(event.getKeyCode())) {
                verticalSelection = false;
            }
        }
        return false;
    }

    /**
     * Called by PApplet class;
     *
     * @param event
     */
    public boolean mouseEvent(MouseEvent event) {
        if (!isManual()) {
            return false;
        }
        if (MouseEventManager.ACTION.DOWN.equals(event.getAction())) {
            floorTarget = currentTarget();   // the foot may have moved since (sliders, sticks)
        }
        if (
                MouseEventManager.ACTION.DOWN.equals(event.getAction()) ||
                MouseEventManager.ACTION.DRAG.equals(event.getAction())
        ) {
            if (verticalSelection) {
                this.verticalPlaneSelect();
            }
            if (horizontalSelection) {
                this.horizontalPlaneSelect();
            }
        }
        return false;
    }

    /** "Show All Leg Limits": every leg's horizontal limit plane, not only the selected one's */
    public void setShowAllLimits(boolean on) {
        this.showAllLimits = on;
    }

    /** The leg's horizontal limit plane is drawn: all shown, or the selected leg's plane selection */
    public boolean isHorizontalShown(HexLeg leg) {
        return showAllLimits || isHorizontalSelected(leg);
    }

    public boolean isHorizontalSelected(HexLeg leg) {
        return this.horizontalSelection && leg.equals(this.manualControlGait.getActiveLeg());
    }

    public boolean isVerticalSelected(HexLeg leg) {
        return this.verticalSelection && leg.equals(this.manualControlGait.getActiveLeg());
    }
}
