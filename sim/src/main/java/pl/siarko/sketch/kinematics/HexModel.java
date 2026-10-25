package pl.siarko.sketch.kinematics;

import pl.siarko.robot.BodyPose;
import pl.siarko.robot.JointAngles;
import pl.siarko.robot.LegMount;
import pl.siarko.robot.RobotGeometry;
import pl.siarko.sketch.Config;
import pl.siarko.sketch.kinematics.gait.GaitController;
import pl.siarko.sketch.models.HexBody;
import pl.siarko.sketch.models.HexLeg;
import pl.siarko.sketch.models.SchematicRobot;
import pl.siarko.sketch.render.IRenderJob;
import pl.siarko.sketch.util.Shape;
import processing.core.PApplet;
import processing.core.PVector;

public class HexModel implements IRenderJob {

    HexBody bodyModel;
    PApplet sketch;

    /** The red arrow above the model: the sticks' walking direction (display only - FreeGait drives itself) */
    PVector moveDirection = new PVector();
    private boolean schematic = false;
    private final SchematicRobot schematicRobot = new SchematicRobot();
    private final JointAngles[] schematicAngles = {new JointAngles(), new JointAngles(), new JointAngles(),
            new JointAngles(), new JointAngles(), new JointAngles()};
    private PVector modelRenderPosition = new PVector();

    GaitController gaitController;


    public HexModel(PApplet sketch, GaitController gaitController){
        this.sketch = sketch;
        this.gaitController = gaitController;
        this.bodyModel = new HexBody(sketch);
    }

    public void loadModels(){
        this.bodyModel.loadModels();
    }

    /** The arrow's direction: stick values -100..100 (x sideways, y forward, z height), scaled to length <= 1 */
    public HexModel setMoveDirection(PVector target){
        this.moveDirection.set(this.scaleVector(target, 100));
        return this;
    }

    /**
     * @return world point the camera should look at - the body position when the gait moves the body
     */
    public PVector getCameraFocus(){
        BodyPose pose = this.gaitController.getActiveGait().getDrawnPose();
        return pose == null ? new PVector() : new PVector(pose.x, pose.y, 0);
    }

    public void updatePosition(){
        this.gaitController.advance();
        // the joints coloured by their static load (gaits that know which feet carry)
        JointLoad load = this.gaitController.getActiveGait().getJointLoad();
        HexLeg[] legs = this.gaitController.getMovementController().getAllLegs();
        for(int i = 0; i < legs.length; i++){
            legs[i].setLoad(load, i);
        }
        if(this.gaitController.getActiveGait().getBodyPose() == null){
            this.translateModelZ();
        }
    }

    private void translateModelZ() {
        float minZ = gaitController.getMovementController().getLeg(0).getTarget().z;
        for(HexLeg leg: this.gaitController.getMovementController().getAllLegs()){
            float z = leg.getTarget().z;
            if(z < minZ){ minZ = z;}
        }
        this.modelRenderPosition.z = -minZ+Config.FLOOR_LEG_Z_POSITION;
    }

    /** Lines instead of the STL parts (the Schematic checkbox, simctl.py render --schematic) */
    public boolean isSchematic() {
        return schematic;
    }

    public void setSchematic(boolean schematic) {
        this.schematic = schematic;
    }

    @Override
    public void render(PApplet sketch) {
        this.sketch.push();
        this.gaitController.getActiveGait().renderWorld(this.sketch);
        BodyPose pose = this.gaitController.getActiveGait().getDrawnPose();
        if(pose != null){
            this.sketch.translate(pose.x, pose.y, pose.z);
            // body -> world = roll (about y), pitch (about x), yaw (Frames): applied outermost first
            this.sketch.rotateZ(pose.yaw);
            this.sketch.rotateX(pose.pitch);
            this.sketch.rotateY(pose.roll);
        }else{
            this.sketch.translate(this.modelRenderPosition.x, this.modelRenderPosition.y, this.modelRenderPosition.z);
        }
        HexLeg[] legs = this.gaitController.getMovementController().getAllLegs();
        if(schematic){
            for(int i = 0; i < legs.length; i++){
                legs[i].getAngles(schematicAngles[i]);
            }
            schematicRobot.draw(this.sketch, schematicAngles);
        }else{
            this.bodyModel.draw();
            for(HexLeg leg: legs){
                leg.draw();
            }
        }
        drawTargetVector();
        this.sketch.pop();
        if(pose != null){
            drawMeasuredTilt(pose, this.gaitController.getActiveGait().getMeasuredUp());
        }
    }

    /** The tilt planes reach this far out, times the coxa joints' polygon (the body model hides one of its own size) */
    private static final float TILT_PLANE_SCALE = 1.6f;
    /** The tilt planes' up line, mm */
    private static final float TILT_UP_LINE = 60;

    /**
     * The IMU's measured tilt (the robot's telemetry, a recording) next to the commanded one: the body's outline
     * (through the coxa joints, enlarged) tilted as commanded (white) and as measured (cyan), the front marked by a line
     */
    private void drawMeasuredTilt(BodyPose pose, float[] up){
        if(up == null){
            return;
        }
        this.sketch.push();
        this.sketch.translate(pose.x, pose.y, pose.z);
        this.sketch.rotateZ(pose.yaw);
        this.sketch.rotateX(pose.pitch);
        this.sketch.rotateY(pose.roll);
        drawTiltPlane(230, 230, 230);
        this.sketch.pop();
        // measured: the shortest turn taking the measured up (body frame) to vertical - no Euler angles, any orientation
        // (past vertical the roll / pitch view turned about the vertical)
        this.sketch.push();
        this.sketch.translate(pose.x, pose.y, pose.z);
        this.sketch.rotateZ(pose.yaw);
        float kx = up[1], ky = -up[0];   // up x (0, 0, 1)
        float s = (float) Math.hypot(kx, ky);
        float angle = (float) Math.acos(Math.max(-1, Math.min(1, up[2])));
        if(s > 1e-6f){
            this.sketch.rotate(angle, kx / s, ky / s, 0);
        }else if(up[2] < 0){
            this.sketch.rotate(PApplet.PI, 1, 0, 0);   // straight upside down: any horizontal axis
        }
        drawTiltPlane(40, 220, 255);
        this.sketch.pop();
    }

    /** The body's outline through the coxa joints (enlarged) and a line to the front, in the current frame */
    private void drawTiltPlane(int r, int g, int b){
        this.sketch.push();
        this.sketch.noFill();
        this.sketch.stroke(r, g, b);
        this.sketch.strokeWeight(3);
        this.sketch.beginShape();
        for(int i = 0; i < RobotGeometry.LEG_COUNT; i++){
            LegMount m = RobotGeometry.LEGS[i];
            this.sketch.vertex(m.x * TILT_PLANE_SCALE, m.y * TILT_PLANE_SCALE, m.z);
        }
        this.sketch.endShape(PApplet.CLOSE);
        this.sketch.line(0, 0, 0, 0, RobotGeometry.LEGS[0].y * TILT_PLANE_SCALE * 1.3f, 0);   // the front
        this.sketch.line(0, 0, 0, 0, 0, TILT_UP_LINE);   // the body's up: points down when it lies upside down
        this.sketch.pop();
    }

    @Override
    public Class<? extends IRenderJob>[] getRenderDependencies() {
        return new Class[0];
    }

    /** The walking direction as a red arrow above the model (its length: how far the sticks are out) */
    private void drawTargetVector(){
        if(this.moveDirection.mag() == 0){
            return;
        }
        this.sketch.push();
        this.sketch.translate(0,0,50);   // above the model
        this.sketch.rotateZ(this.moveDirection.heading());
        this.sketch.rotateY(elevation(this.moveDirection));
        drawArrow(50*this.moveDirection.mag());
        this.sketch.pop();
    }

    /** The angle that turns the +X axis (already turned to direction's heading) up / down onto direction, rad */
    private static float elevation(PVector direction){
        // the horizontal part to measure the vertical angle from; straight up / down: any horizontal axis
        PVector ground = new PVector(direction.x, direction.y, 0);
        if(ground.mag() == 0){
            ground.x = 1;
        }
        // angleBetween has no sign: rotateY by a positive angle turns +X down
        return PVector.angleBetween(direction, ground) * (direction.z < 0 ? 1 : -1);
    }

    /** An arrow along +X from the origin: the shaft, a cone at its end */
    private void drawArrow(float length){
        this.sketch.stroke(255,0,0);
        this.sketch.strokeWeight(10);
        this.sketch.line(0,0,0, length, 0, 0);
        this.sketch.fill(255,0,0);
        this.sketch.strokeWeight(1);
        this.sketch.stroke(200,0,0);
        this.sketch.noLights();
        // Shape.cylinder points along +Y: turn it to +X, at the end of the shaft
        this.sketch.rotateZ((float)-Math.PI/2);
        this.sketch.translate(0,length,0);
        Shape.cylinder(this.sketch, 5, 0, 15, 20);
        this.sketch.lights();
    }

    /**
     * Scales Vector so that it's max length is 1
     * Like normalization but not really - length is proportional to input
     * @param input Input vector to be scaled to normal-ish vector
     * @param maxLen Max expected input vector length
     * @return Scaled Vector
     */
    private PVector scaleVector(PVector input, float maxLen) {
        float currentLen = input.mag();
        float newLen = currentLen/maxLen;
        newLen = (newLen > 1 ? 1 : newLen); //constraint for when vector magnitude is larger than expected
        float proportions = newLen/currentLen;
        PVector result = new PVector(0,0,0);
        if(currentLen > 0){
            result.x = proportions*input.x;
            result.y = proportions*input.y;
            result.z = proportions*input.z;
        }
        return result;
    }
}
