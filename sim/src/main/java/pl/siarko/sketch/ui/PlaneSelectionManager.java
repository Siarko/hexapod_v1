package pl.siarko.sketch.ui;

import pl.siarko.di.AutoDependency;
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

import java.awt.*;

import static controlP5.ControlP5Constants.PI;
import static pl.siarko.sketch.Config.*;
import static processing.core.PConstants.OPEN;

public class PlaneSelectionManager implements IRenderJob, IMouseEventHandler, IKeyEventHandler {

    private PApplet sketch;
    @AutoDependency
    private GaitController gaitController;
    @AutoDependency
    private ManualControlGait manualControlGait;

    /**
     * Position of horizontalPlane
     */
    private PVector floorPosition = new PVector();
    /**
     * Normal vector of horizontalPlane - pointing up
     */
    private final PVector floorNormal = new PVector(0, 0, 1);

    PVector floorTarget = null;

    private boolean verticalSelection = false, horizontalSelection = false;
    private final int markerLength = 30;

    public PlaneSelectionManager(PApplet sketch) {
        this.sketch = sketch;

        sketch.registerMethod("mouseEvent", this);
    }

    /**
     * Update leg target position after selection on vertical plane
     */
    private void verticalPlaneSelect() {
        HexLeg activeLeg = manualControlGait.getActiveLeg();
        PVector verticalClick = this.getPositionOnVerticalPlane();
        PVector relativeVerticalClick = activeLeg.getRelativePosition(verticalClick);
        PVector newFloorTarget = new PVector(
                relativeVerticalClick.x,
                relativeVerticalClick.y,
                relativeVerticalClick.z + activeLeg.getDrawingTranslations().z
        );
        if(floorTarget == null){
            floorTarget = new PVector().set(activeLeg.getTarget());
        }
        if (activeLeg.isInRangeOfMotion(newFloorTarget)) {
            floorPosition.z = verticalClick.z;
            floorTarget.set(newFloorTarget);
            this.updateGaitTarget();
        }
    }

    /**
     * On CTRL + mouse drag - update position after click on horizontal plane
     */
    private void horizontalPlaneSelect() {
        HexLeg activeLeg = manualControlGait.getActiveLeg();
        PVector floorClick = Camera.getUnProjectedPointOnPlane(sketch.mouseX, sketch.mouseY, floorPosition, floorNormal);
        PVector relativeFloorClick = activeLeg.getRelativePosition(floorClick);
        if (floorTarget != null) {
            relativeFloorClick.z = floorTarget.z;
        }
        if (activeLeg.isInRangeOfMotion(relativeFloorClick)) {
            floorTarget = relativeFloorClick;
            this.updateGaitTarget();
        }
    }

    private void updateGaitTarget() {
        manualControlGait.setTarget(this.floorTarget);
    }

    @Override
    public void render(PApplet sketch) {
        //other Gait selected than manual
        if (!gaitController.getActiveGait().getId().equals(GaitController.GAIT_ID.MANUAL)) {
            return;
        }
        if (this.floorTarget != null) {
            PVector t = manualControlGait.getActiveLeg().getAbsolutePosition(floorTarget);
            sketch.push();
            sketch.translate(t.x, t.y, t.z);
            sketch.strokeWeight(3);
            sketch.stroke(255, 0, 0);
            sketch.line(-markerLength, 0, 0, markerLength, 0, 0);
            sketch.stroke(0, 255, 0);
            sketch.line(0, -markerLength, 0, 0, markerLength, 0);
            sketch.stroke(0, 0, 255);
            sketch.line(0, 0, -markerLength, 0, 0, markerLength);
            sketch.pop();
        }
    }

    /**
     * @return
     */
    private PVector getPositionOnVerticalPlane() {
        PVector pos = manualControlGait.getActiveLeg().getDrawingTranslations();
        PVector norm = new PVector(0, 1, 0);
        norm.rotate(manualControlGait.getActiveLeg().getJointRotation(HexLeg.Joint.COXA));
        return Camera.getUnProjectedPointOnPlane(sketch.mouseX, sketch.mouseY, pos, norm);
    }

    @Override
    public Class<? extends IRenderJob>[] getRenderDependencies() {
        return new Class[]{HexModel.class};
    }

    public void setTarget(PVector target) {
        this.floorTarget = new PVector().set(target);
        this.floorPosition.z = this.floorTarget.z;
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
        //Manual gait not selected
        if (!gaitController.getActiveGait().getId().equals(GaitController.GAIT_ID.MANUAL)) {
            return false;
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

    public boolean isHorizontalSelected(HexLeg leg) {
        return this.horizontalSelection && leg.equals(this.manualControlGait.getActiveLeg());
    }

    public boolean isVerticalSelected(HexLeg leg) {
        return this.verticalSelection && leg.equals(this.manualControlGait.getActiveLeg());
    }
}
