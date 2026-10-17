package pl.siarko.sketch.kinematics.gait;

import pl.siarko.sketch.kinematics.gait.exception.TargetPositionNotSet;
import pl.siarko.sketch.models.HexLeg;
import pl.siarko.sketch.util.Geometry;
import processing.core.PVector;

public class MovementService {

    private HexLeg leg;

    private static float parableHeight = 0;

    private boolean parableMode = false;

    private float parableLength = 0;
    private PVector targetPosition = null;

    private boolean targetReached = true;

    /**
     * Length of single division of a step
     */
    private float stepDivision = 0.5f;

    /**
     * @return Parable height - used also as offset for resolving bounding box
     */
    public static float getParableHeight() {
        return parableHeight;
    }

    public static void setParableHeight(float parableHeight) {
        MovementService.parableHeight = parableHeight;
    }

    public MovementService(HexLeg parent){
        this.setLeg(parent);
    }



    public PVector advance(PVector direction) throws TargetPositionNotSet {
        return this.getLeg().getTarget();
    }

    private PVector advanceLine(PVector currentPosition) throws TargetPositionNotSet {
        if(this.targetPosition == null){
            throw new TargetPositionNotSet();
        }
        PVector direction = new PVector().set(this.getTargetPosition()).sub(currentPosition);
        float x = new PVector().set(currentPosition).sub(this.getTargetPosition()).mag();
        if(x <= this.getStepDivision()){
            this.setTargetReached(true);
            return this.getTargetPosition();
        }
        return new PVector().set(currentPosition).add(direction.normalize().mult(this.getStepDivision()));
    }

    private PVector advanceParable(PVector currentPosition) throws TargetPositionNotSet {
        if(this.getTargetPosition() == null){ throw new TargetPositionNotSet(); }

        PVector direction = new PVector().set(this.getTargetPosition()).sub(currentPosition);
        float x = new PVector().set(currentPosition).sub(this.getTargetPosition()).mag();
        if(this.getParableLength() == 0){
            this.parableLength = x;
        }

        if(x <= this.getStepDivision()){
            this.setTargetReached(true);
            return this.getTargetPosition();
        }
        float y = Geometry.getParabolaYPoint(
                new PVector(),
                new PVector(this.parableLength/2, MovementService.getParableHeight()),
                new PVector(this.parableLength, 0),
                x
        );
        PVector newPosition = new PVector().set(currentPosition).add(direction.normalize().mult(this.getStepDivision()));
        newPosition.z = this.getTargetPosition().z + y;
        return newPosition;
    }

    private PVector generateTarget(HexLeg leg, PVector normal, float z){
        PVector target = leg.getBorderFromDirection(normal, z, 0, 0);
        target.sub(new PVector().set(normal).mult(2));
        return target;
    }

    private PVector invertVector(PVector vector){
        return new PVector().set(vector).mult(-1);
    }

    public boolean isTargetReached() {
        return targetReached;
    }

    public MovementService setTargetReached(boolean targetReached) {
        this.targetReached = targetReached;
        return this;
    }

    public float getParableLength() {
        return this.parableLength;
    }

    public MovementService setParableStart() {
        this.parableLength = 0;
        return this;
    }

    public PVector getTargetPosition() {
        return targetPosition;
    }

    public MovementService setTargetPosition(PVector targetPosition) {
        this.targetPosition = targetPosition;
        return this;
    }

    public boolean isParableMode() {
        return parableMode;
    }

    public MovementService setParableMode(boolean parableMode) {
        this.parableMode = parableMode;
        return this;
    }

    public float getStepDivision() {
        return stepDivision;
    }

    public MovementService setStepDivision(float stepDivision) {
        this.stepDivision = stepDivision;
        return this;
    }

    /**
     * @return assigned leg
     */
    public HexLeg getLeg() {
        return leg;
    }

    /**
     * @param leg assigned leg
     * @return this
     */
    public MovementService setLeg(HexLeg leg) {
        this.leg = leg;
        return this;
    }
}
