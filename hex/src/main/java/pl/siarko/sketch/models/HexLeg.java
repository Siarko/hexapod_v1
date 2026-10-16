package pl.siarko.sketch.models;

import pl.siarko.di.AutoDependency;
import pl.siarko.di.InstanceType;
import pl.siarko.sketch.kinematics.IK;
import pl.siarko.sketch.kinematics.LegMovementAreaResolver;
import pl.siarko.sketch.kinematics.gait.MovementService;
import pl.siarko.sketch.ui.PlaneSelectionManager;
import pl.siarko.sketch.ui.configurators.GaitControls;
import processing.core.PApplet;
import processing.core.PConstants;
import processing.core.PVector;
import pl.siarko.sketch.Config;
import pl.siarko.sketch.models.modelLoader.ModelLoader;
import pl.siarko.sketch.models.set.ModelSet;
import pl.siarko.sketch.models.set.PositionedModel;

import java.awt.*;

public class HexLeg extends DrawableModel {

    private Segment coxa;
    private Segment femur;
    private Segment tibia;

    private PVector drawingTranslations = new PVector();
    private PVector drawingRotations = new PVector();

    private PVector lastTarget = new PVector(Config.MAX_LEG_LEN, 0, 0);
    private PVector lastTargetNormalized = new PVector(Config.MAX_LEG_LEN, 0, 0);

    private Color BBColor = new Color(0xFFFFFF);
    private Color BBDarkerColor = BBColor.darker();

    private float originRotation = 0;

    @AutoDependency
    private LegMovementAreaResolver legMovementAreaResolver;
    @AutoDependency(instanceType = InstanceType.NEW, injectParent = true)
    private MovementService movementService;
    @AutoDependency(instanceType = InstanceType.NEW, injectParent = true)
    private LegLimitsRenderer legLimitsRenderer;

    IK ik;

    public HexLeg(PApplet sketch) {
        super(sketch);

        ik = new IK();
        ik.setOffsets(0, 0, -1.26536371f);
        ik.setCoxaLength(Config.COXA_L);
        ik.setFemurLength(Config.FEMUR_L);
        ik.setTibiaLength(Config.TIBIA_L);

        coxa = new Segment(new PVector(), Config.COXA_L, sketch);
        femur = new Segment(coxa, Config.FEMUR_L, sketch);
        tibia = new Segment(femur, Config.TIBIA_L, sketch);
        coxa.setRotationAxis(new PVector(0, 0, 1));
        femur.setRotationAxis(new PVector(0, 1, 0));
        tibia.setRotationAxis(new PVector(0, 1, 0)).setRotationOffset(1.26536371f);
    }

    public void loadModels() {
        coxa.setModel(
                new LegPartModel(sketch).setModelSet(
                        new ModelSet(sketch)
                                .addModel(
                                        new PositionedModel(sketch, ModelLoader.loadSTL(sketch, "joint_top"))
                                                .translate(new PVector(3, 0, 17f))
                                                .rotate(new PVector(PApplet.radians(180), 0, PApplet.radians(180)))
                                )
                                .addModel(
                                        new PositionedModel(sketch, ModelLoader.loadSTL(sketch, "joint_bottom"))
                                                .translate(new PVector(5.5f, 0, -17f))
                                                .rotate(new PVector(0, 0, PApplet.radians(180)))
                                )
                                .addModel(
                                        new PositionedModel(sketch, ModelLoader.loadSTL(sketch, "joint_cross"))
                                                .translate(new PVector(14f, 0, 0))
                                                .rotate(new PVector(0, PApplet.radians(90), 0))
                                )
                                .addModel(
                                        new PositionedModel(sketch, ModelLoader.loadSTL(sketch, "joint_top"))
                                                .translate(new PVector(25, 17, 0))
                                                .rotate(new PVector(PApplet.radians(90), 0, 0))
                                )
                                .addModel(
                                        new PositionedModel(sketch, ModelLoader.loadSTL(sketch, "joint_bottom"))
                                                .translate(new PVector(22.5f, -17, 0))
                                                .rotate(new PVector(PApplet.radians(270), 0, 0))
                                )
                )
        );
        femur.setModel(
                new LegPartModel(sketch).setModelSet(
                        new ModelSet(sketch)
                                .addModel(
                                        new PositionedModel(sketch, ModelLoader.loadSTL(sketch, "leg_top"))
                                                .translate(new PVector(21.5f, 11, 0))
                                                .rotate(new PVector(PApplet.radians(270), 0, 0))
                                ).addModel(
                                new PositionedModel(sketch, ModelLoader.loadSTL(sketch, "leg_bottom"))
                                        .translate(new PVector(21.5f, -6.5f, 0))
                                        .rotate(new PVector(PApplet.radians(270), 0, 0))
                        )
                )
        );
        tibia.setModel(
                new LegPartModel(sketch).setModelSet(
                        new ModelSet(sketch)
                                .addModel(
                                        new PositionedModel(sketch, ModelLoader.loadSTL(sketch, "foot_top"))
                                                .translate(new PVector(23, 18, 0))
                                                .rotate(new PVector(PApplet.radians(90), 0, 0))
                                )
                                .addModel(
                                        new PositionedModel(sketch, ModelLoader.loadSTL(sketch, "foot_ground"))
                                                .translate(new PVector(54.4f, 0, 0))
                                                .rotate(new PVector())
                                ).addModel(
                                new PositionedModel(sketch, ModelLoader.loadSTL(sketch, "foot_bottom"))
                                        .translate(new PVector(26f, -18, 0))
                                        .rotate(new PVector(PApplet.radians(90), 0, 0))
                        )
                )
        );
    }

    public float getOriginRotation() {
        return originRotation;
    }

    public HexLeg setOriginRotation(float originRotation) {
        this.originRotation = originRotation;
        this.coxa.setMaxTopRotation(this.coxa.getMaxTopRotation() - originRotation);
        this.coxa.setMaxBottomRotation(this.coxa.getMaxBottomRotation() - originRotation);
        return this;
    }

    public HexLeg setBBColor(Color BBColor) {
        this.BBColor = BBColor;
        this.BBDarkerColor = BBColor.darker();
        return this;
    }

    public Color getBBColor() {
        return this.BBColor;
    }

    public enum Joint {
        COXA, FEMUR, TIBIA;
    }

    public PVector getTarget() {
        return this.lastTarget;
    }

    public PVector getLastCorrectTarget() {
        return this.lastTargetNormalized;
    }

    public void move(PVector target) {
        this.lastTarget = new PVector(target.x, target.y, target.z);
        if (this.isInRangeOfMotion(this.lastTarget)) {
            this.lastTargetNormalized.set(this.lastTarget);
        }else{
            //System.err.println("Trying to move out of bounds! "+target+" D: "+new PVector().set(this.lastTargetNormalized).sub(target).mag()+" L:"+target.mag());
        }
        IK.IKResult angles = ik.calculate(this.lastTargetNormalized);
        this.setRotation(angles.getAngleCoxa(), HexLeg.Joint.COXA);
        this.setRotation(angles.getAngleFemur(), HexLeg.Joint.FEMUR);
        this.setRotation(angles.getAngleTibia(), HexLeg.Joint.TIBIA);
    }


    public boolean isInRangeOfMotion(PVector target) {
        IK.IKResult angles = ik.calculate(new PVector().set(target));
        return this.coxa.isAngleInRange(angles.getAngleCoxa()) &&
                this.femur.isAngleInRange(angles.getAngleFemur()) &&
                this.tibia.isAngleInRange(angles.getAngleTibia());
    }

    public PVector getBorderFromDirection(PVector directionVector, float height, float topOffset) {
        PVector border = this.legMovementAreaResolver.getLengthBounds(height, topOffset);
        PVector originPoint = new PVector((border.y - border.x) / 2 + border.x, 0);
        PVector result = this.legMovementAreaResolver.getBorderByVector(border, directionVector.normalize(), originPoint, this.coxa.getMaxTopRotation(), this.coxa.getMaxBottomRotation());
        if (result == null) {
            return this.getTarget();
        }
        result.z = height;
        return result;
    }

    public PVector getBorderFromDirection(PVector directionVector, float height, float topOffset, float sideOffsets) {
        PVector border = this.legMovementAreaResolver.getLengthBounds(height, topOffset);
        border.x += sideOffsets;
        border.y -= sideOffsets;
        //PVector originPoint = new PVector((border.y - border.x) / 2 + border.x, 0);
        PVector originPoint = new PVector(this.getTarget().x, this.getTarget().y);
        PVector result = this.legMovementAreaResolver.getBorderByVector(
                border,
                directionVector.normalize(),
                originPoint,
                this.coxa.getMaxTopRotation()+PApplet.radians(sideOffsets),
                this.coxa.getMaxBottomRotation()-PApplet.radians(sideOffsets)
        );
        if (result == null) {
            return this.getTarget();
        }
        result.z = height;
        return result;
    }

    public MovementService getWalkerService(){
        return this.movementService;
    }

    @Override
    public void draw() {
        super.sketch.pushMatrix();
        super.sketch.translate(this.drawingTranslations.x, this.drawingTranslations.y, this.drawingTranslations.z);
        if (this.drawingRotations.x != 0) {
            super.sketch.rotateX(PApplet.radians(this.drawingRotations.x));
        }
        if (this.drawingRotations.y != 0) {
            super.sketch.rotateY(PApplet.radians(this.drawingRotations.y));
        }
        if (this.drawingRotations.z != 0) {
            super.sketch.rotateZ(PApplet.radians(this.drawingRotations.z));
        }

        this.legLimitsRenderer.render(super.sketch);

        coxa.draw();
        femur.draw();
        tibia.draw();
        super.sketch.popMatrix();

    }



    public void rotate(float angle, Joint joint) {
        if (joint.equals(Joint.COXA)) {
            coxa.rotate(angle);
        }
        if (joint.equals(Joint.FEMUR)) {
            femur.rotate(angle);
        }
        if (joint.equals(Joint.TIBIA)) {
            tibia.rotate(angle);
        }
    }

    public void setRotation(float angle, Joint joint) {
        if (joint.equals(Joint.COXA)) {
            coxa.setRotation(angle);
        }
        if (joint.equals(Joint.FEMUR)) {
            femur.setRotation(angle);
        }
        if (joint.equals(Joint.TIBIA)) {
            tibia.setRotation(angle);
        }
    }

    public float getJointRotation(Joint joint) {
        if (joint.equals(Joint.COXA)) {
            return coxa.getRotation();
        }
        if (joint.equals(Joint.FEMUR)) {
            return femur.getRotation();
        }
        if (joint.equals(Joint.TIBIA)) {
            return tibia.getRotation();
        }
        return 0;
    }

    /**
     * Transforms given position to leg's local frame of reference
     *
     * @param absolutePosition
     * @return position transformed to leg's frame of reference
     */
    public PVector getRelativePosition(PVector absolutePosition) {
        PVector position = new PVector().set(absolutePosition);
        position.sub(this.drawingTranslations);
        position.x *= drawingTranslations.x > 0 ? 10 : -10;
        position.y *= drawingTranslations.x > 0 ? 10 : -10;
        position.z *= 10;
        return position;
    }

    /**
     * Transforms given position to absolute (global) frame of reference
     *
     * @param relativePosition
     * @return
     */
    public PVector getAbsolutePosition(PVector relativePosition) {
        PVector position = new PVector().set(relativePosition);
        position.x /= drawingTranslations.x > 0 ? 10 : -10;
        position.y /= drawingTranslations.x > 0 ? 10 : -10;
        position.z /= 10;
        position.add(this.drawingTranslations);
        return position;
    }

    public void setDrawingTranslations(PVector drawingTranslations) {
        this.drawingTranslations = drawingTranslations;
    }

    public PVector getDrawingTranslations() {
        return drawingTranslations;
    }

    public void setDrawingRotations(PVector drawingRotations) {
        this.drawingRotations = drawingRotations;
    }

    public Segment getCoxa() {
        return coxa;
    }

    public Segment getFemur() {
        return femur;
    }

    public Segment getTibia() {
        return tibia;
    }
}
