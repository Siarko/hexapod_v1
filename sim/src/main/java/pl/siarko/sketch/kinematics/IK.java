package pl.siarko.sketch.kinematics;

import processing.core.PApplet;
import processing.core.PVector;
import pl.siarko.sketch.models.HexLeg;

/** Inverse Kinematics (Position -> angles) */
public class IK extends AbstractKinematicModel{

    public static class IKResult{
        private float angleCoxa;
        private float angleFemur;
        private float angleTibia;

        public IKResult(float c, float f, float t){
            this.angleCoxa = c;
            this.angleFemur = f;
            this.angleTibia = t;
        }

        public float getAngleCoxa() {
            return angleCoxa;
        }

        public float getAngleFemur() {
            return angleFemur;
        }

        public float getAngleTibia() {
            return angleTibia;
        }

        private IKResult offset(PVector offsets) {
            this.angleCoxa += offsets.x;
            this.angleFemur += offsets.y;
            this.angleTibia += offsets.z;
            return this;
        }

        public PVector asVector(){
            return new PVector(angleCoxa, angleFemur, angleTibia);
        }
    }

    private PVector offsets = new PVector();

    public IK setOffsets(float coxa, float femur, float tibia) {
        this.offsets = new PVector(coxa, femur, tibia);
        return this;
    }

    /*public IKResult calculate(PVector target){
        float theta1 = PApplet.atan2(target.y, target.x);
        PVector coxaVec = new PVector(coxaLength, 0).rotate(theta1);
        float r1 = PApplet.sqrt(PApplet.pow(target.x-coxaVec.x, 2) +PApplet.pow(target.y-coxaVec.y, 2));
        float phi2 = PApplet.atan(-target.z/r1);
        float r3 = PApplet.sqrt(PApplet.pow(r1,2)+PApplet.pow(target.z,2));
        float phi1 = PApplet.acos((PApplet.pow(tibiaLength,2)-PApplet.pow(femurLength,2)-PApplet.pow(r3, 2))/(-2*femurLength*r3));
        float theta2 = phi2-phi1;
        float phi3 = PApplet.acos((PApplet.pow(r3,2)-PApplet.pow(femurLength,2)-PApplet.pow(tibiaLength,2))/(-2*femurLength*tibiaLength));
        float theta3 = PApplet.PI-phi3;

        return new IKResult(theta1, theta2, theta3);
    }*/

    public IKResult calculate(PVector target){
        float theta1 = PApplet.atan2(target.y, target.x);
        float rotatedX = (new PVector(target.x, target.y)).mag();
        PVector transTarget = new PVector(rotatedX-coxaLength, -target.z);
        float gamma = (float)Math.atan2(transTarget.y, transTarget.x);
        float len = (float)Math.pow(transTarget.x, 2) + (float)Math.pow(transTarget.y, 2);
        float q2 = (float)-Math.acos((len-Math.pow(femurLength, 2)-Math.pow(tibiaLength, 2))/(2*femurLength*tibiaLength));
        float q1 = gamma+(float) Math.atan2((tibiaLength*Math.sin(q2)),(femurLength+tibiaLength*Math.cos(q2)));

        return new IKResult(theta1, q1, -q2).offset(this.offsets);
    }

}
