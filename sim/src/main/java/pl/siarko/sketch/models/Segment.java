package pl.siarko.sketch.models;

import pl.siarko.robot.RobotGeometry;
import processing.core.PApplet;
import processing.core.PVector;

public class Segment {

    private final PApplet sketch;
    private Segment parent;
    private PVector origin;
    private final PVector end;
    private DrawableModel model;

    private PVector rotationAxis = new PVector();
    private float rotation = 0;
    private float maxTopRotation = -RobotGeometry.SERVO_RANGE/2;
    private float maxBottomRotation = RobotGeometry.SERVO_RANGE/2;
    private float rotationOffset = 0;
    /** Static load, share of the servo's stall torque; -1 = not known */
    private float load = -1;

    public Segment(PVector origin, float length, PApplet sketch){
        this.origin = origin;
        this.sketch = sketch;
        this.end = new PVector(length, 0);
    }

    public Segment(Segment parent, float length, PApplet sketch){
        this(PVector.add(parent.origin, parent.end), length, sketch);
        this.parent = parent;
    }

    public void draw(){
        update();
        if(this.parent != null){
            sketch.translate(parent.end.x, parent.end.y, parent.end.z);
        }
        this.doRotation(this.rotationAxis, this.rotation+this.getRotationOffset());

        if(this.model != null) {
            this.model.draw();
        }
        sketch.stroke(255);
        sketch.line(0,0, 0, end.x, end.y, end.z);

    }

    public float getLoad() {
        return load;
    }

    public void setLoad(float load) {
        this.load = load;
    }

    public boolean isAngleInRange(float angle){
        return angle > this.getMaxTopRotation() && angle < this.getMaxBottomRotation();
    }

    private void update(){
        if(this.parent != null){
            this.origin = PVector.add(parent.origin, this.parent.end);
        }
    }

    private void doRotation(PVector axis, float value){
        if(axis.x == 1){sketch.rotateX(value);}
        if(axis.y == 1){sketch.rotateY(value);}
        if(axis.z == 1){sketch.rotateZ(value);}
    }

    public void setModel(DrawableModel model) {
        this.model = model;
        this.model.setSegment(this);
    }

    public void setRotation(float rotation){
        if(rotation < this.getMaxTopRotation() || rotation > this.getMaxBottomRotation()){
            this.setRotation(this.getRotationOffset());
            System.err.println("Trying to set rotation out of bounds!");
        }else{
            this.rotation = rotation;
        }
    }

    public Segment setRotationAxis(PVector rotationAxis) {
        this.rotationAxis = rotationAxis;
        return this;
    }

    public PVector getRotationAxis(){
        return this.rotationAxis;
    }

    public float getRotation(){
        return this.rotation;
    }

    public void rotate(float value){
        this.setRotation(this.rotation+value);
    }

    public boolean hasParent(){
        return this.parent != null;
    }

    public float getMaxTopRotation() {
        return maxTopRotation;
    }
    public float getMaxBottomRotation() {
        return maxBottomRotation;
    }

    public void setMaxTopRotation(float maxRotation) {
        this.maxTopRotation = maxRotation;
    }
    public void setMaxBottomRotation(float maxRotation) {
        this.maxBottomRotation = maxRotation;
    }

    public PVector getParentRotationAxis(){
        if(this.parent != null){
            return this.parent.rotationAxis;
        }
        return null;
    }

    public float getParentRotation(){
        if(this.parent != null){
            return this.parent.rotation;
        }
        return 0;
    }

    public float getRotationOffset() {
        return rotationOffset;
    }

    public Segment setRotationOffset(float rotationOffset) {
        this.rotationOffset = rotationOffset;
        return this;
    }
}
