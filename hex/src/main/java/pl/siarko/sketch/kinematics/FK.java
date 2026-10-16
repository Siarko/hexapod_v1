package pl.siarko.sketch.kinematics;

import processing.core.PVector;

/** Forward kinematics (angles -> position) */
public class FK extends AbstractKinematicModel {

    /*
    * Angles in radians
    * Calculate end effector position with given angles
    * */
    public PVector calculate(PVector angles){
        float x1 = (float)(this.femurLength*Math.cos(angles.y)+this.tibiaLength*Math.cos(angles.y+angles.z))+this.coxaLength;
        PVector xy = new PVector(x1,0,0).rotate(angles.x);
        return new PVector(
                xy.x,
                xy.y,
                -(float)Math.round((this.femurLength*Math.sin(angles.y)+this.tibiaLength*(Math.sin(angles.y+angles.z)))*10000)/10000f
        );
    }

}
