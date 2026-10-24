package pl.siarko.sketch.kinematics;

import pl.siarko.robot.BodyPose;
import pl.siarko.robot.JointAngles;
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
        pl.siarko.robot.JointLoad load = this.gaitController.getActiveGait().getJointLoad();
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
    }

    @Override
    public Class<? extends IRenderJob>[] getRenderDependencies() {
        return new Class[0];
    }

    /**
     * Draw red arrow above the model to indicate walking direction
     */
    private void drawTargetVector(){
        if(this.moveDirection.mag() > 0){
            float arrowLen = 50*this.moveDirection.mag();

            //create "ground" - horizontal vector so that we have something to measure vertical angle to
            PVector ground = new PVector(
                    this.moveDirection.x,
                    this.moveDirection.y,
                    0
            );
            // both x and y are 0 - lets set x to 1 so that we have any axis available for measurement
            // doesn't matter if it's x = 1 of -1 - angle is the same
            if(ground.mag() == 0){
                ground.x = 1;
            }

            // measure angle between x/y axis and z
            float zxAngle = PVector.angleBetween(this.moveDirection, ground);
            // let's see if arrow should be up or down depending on direction and change angle
            // because angle doesn't have a sign
            zxAngle *= (this.moveDirection.z < 0 ? 1 : -1);

            this.sketch.push();
            //translate up to move origin above the model
            this.sketch.translate(0,0,50);

            //rotate on x/y
            this.sketch.rotateZ(this.moveDirection.heading());
            // now rotate by z
            this.sketch.rotateY(zxAngle);

            //draw arrow shaft
            this.sketch.stroke(255,0,0);
            this.sketch.strokeWeight(10);
            this.sketch.line(0,0,0, arrowLen, 0, 0);
            this.sketch.fill(255,0,0);
            this.sketch.strokeWeight(1);
            this.sketch.stroke(200,0,0);


            this.sketch.noLights();
            // cylinder is always drawn towards positive X so let's rotate it to y+
            this.sketch.rotateZ((float)-Math.PI/2);
            // move to the end of arrow shaft
            this.sketch.translate(0,arrowLen,0);
            Shape.cylinder(this.sketch, 5, 0, 15, 20);
            this.sketch.lights();

            this.sketch.pop();
        }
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
