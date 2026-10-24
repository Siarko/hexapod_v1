package pl.siarko.sketch.models;

import pl.siarko.di.AutoDependency;
import pl.siarko.di.InstanceType;
import pl.siarko.robot.JointAngles;
import pl.siarko.robot.JointLoad;
import pl.siarko.robot.LegKinematics;
import pl.siarko.robot.LegMount;
import pl.siarko.robot.RobotGeometry;
import processing.core.PApplet;
import processing.core.PVector;
import pl.siarko.sketch.models.modelLoader.ModelLoader;
import pl.siarko.sketch.models.set.ModelSet;
import pl.siarko.sketch.models.set.PositionedModel;

import java.awt.*;

public class HexLeg extends DrawableModel {

    private Segment coxa;
    private Segment femur;
    private Segment tibia;

    private LegMount mount = new LegMount(0, 0, 0, 0, 0);
    private PVector mountPosition = new PVector();

    private PVector lastTarget = new PVector(RobotGeometry.MAX_LEG_LENGTH, 0, 0);
    private PVector lastTargetNormalized = new PVector(RobotGeometry.MAX_LEG_LENGTH, 0, 0);

    private Color BBColor = new Color(0xFFFFFF);
    private Color BBDarkerColor = BBColor.darker();

    @AutoDependency(instanceType = InstanceType.NEW, injectParent = true)
    private LegLimitsRenderer legLimitsRenderer;

    /** move / isInRangeOfMotion: the geometric angles of a target (LegKinematics) */
    private final JointAngles targetAngles = new JointAngles();

    public HexLeg(PApplet sketch) {
        super(sketch);


        coxa = new Segment(new PVector(), RobotGeometry.COXA_LENGTH, sketch);
        femur = new Segment(coxa, RobotGeometry.FEMUR_LENGTH, sketch);
        tibia = new Segment(femur, RobotGeometry.TIBIA_LENGTH, sketch);
        coxa.setRotationAxis(new PVector(0, 0, 1));
        femur.setRotationAxis(new PVector(0, 1, 0));
        tibia.setRotationAxis(new PVector(0, 1, 0)).setRotationOffset(RobotGeometry.TIBIA_ANGLE_OFFSET);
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

    /**
     * Attach the leg to the body - sets its position, frame orientation and coxa range
     */
    public HexLeg setMount(LegMount mount) {
        this.mount = mount;
        this.mountPosition = new PVector(mount.x, mount.y, mount.z);
        this.coxa.setMaxTopRotation(mount.coxaCenter - RobotGeometry.SERVO_RANGE / 2);
        this.coxa.setMaxBottomRotation(mount.coxaCenter + RobotGeometry.SERVO_RANGE / 2);
        return this;
    }

    public LegMount getMount() {
        return mount;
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
        PVector t = this.lastTargetNormalized;
        LegKinematics.DEFAULT.inverse(t.x, t.y, t.z, targetAngles);
        // the tibia segment's rotation is measured from its offset (RobotGeometry.TIBIA_ANGLE_OFFSET)
        this.setRotation(targetAngles.coxa, HexLeg.Joint.COXA);
        this.setRotation(targetAngles.femur, HexLeg.Joint.FEMUR);
        this.setRotation(targetAngles.tibia - RobotGeometry.TIBIA_ANGLE_OFFSET, HexLeg.Joint.TIBIA);
    }


    /**
     * Joints straight from geometric angles (e.g. the servo model) - clamped to the segment ranges, where
     * setRotation would reset an out of range joint
     */
    public void setAngles(JointAngles angles) {
        // the foot for the target markers (LegLimitsRenderer) - move() sets it from the target
        float[] foot = new float[3];
        LegKinematics.DEFAULT.forward(angles, foot);
        this.lastTarget = new PVector(foot[0], foot[1], foot[2]);
        this.lastTargetNormalized.set(this.lastTarget);
        setClamped(coxa, angles.coxa);
        setClamped(femur, angles.femur);
        setClamped(tibia, angles.tibia - RobotGeometry.TIBIA_ANGLE_OFFSET);
    }

    /** The joints' static load (shown as the colour of their axes), null = not known */
    public void setLoad(JointLoad load, int leg) {
        coxa.setLoad(load == null ? -1 : load.getShare(leg, 0));
        femur.setLoad(load == null ? -1 : load.getShare(leg, 1));
        tibia.setLoad(load == null ? -1 : load.getShare(leg, 2));
    }

    /** The joints as drawn, geometric angles */
    public JointAngles getAngles(JointAngles out) {
        return out.set(coxa.getRotation(), femur.getRotation(), tibia.getRotation() + RobotGeometry.TIBIA_ANGLE_OFFSET);
    }

    private static void setClamped(Segment segment, float angle) {
        float margin = 1e-4f;
        segment.setRotation(Math.max(segment.getMaxTopRotation() + margin,
                Math.min(segment.getMaxBottomRotation() - margin, angle)));
    }

    public boolean isInRangeOfMotion(PVector target) {
        LegKinematics.DEFAULT.inverse(target.x, target.y, target.z, targetAngles);
        return this.coxa.isAngleInRange(targetAngles.coxa) &&
                this.femur.isAngleInRange(targetAngles.femur) &&
                this.tibia.isAngleInRange(targetAngles.tibia - RobotGeometry.TIBIA_ANGLE_OFFSET);
    }

    @Override
    public void draw() {
        super.sketch.pushMatrix();
        super.sketch.translate(this.mountPosition.x, this.mountPosition.y, this.mountPosition.z);
        super.sketch.rotateZ(this.mount.frameAngle);

        this.legLimitsRenderer.render(super.sketch);

        coxa.draw();
        femur.draw();
        tibia.draw();
        super.sketch.popMatrix();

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
     * @return coxa joint position in the body frame
     */
    public PVector getMountPosition() {
        return mountPosition;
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
