package pl.siarko.sketch.kinematics;

public abstract class AbstractKinematicModel {

    protected float coxaLength, femurLength, tibiaLength;

    public void setCoxaLength(float coxaLength) {
        this.coxaLength = coxaLength;
    }

    public void setFemurLength(float femurLength) {
        this.femurLength = femurLength;
    }

    public void setTibiaLength(float tibiaLength) {
        this.tibiaLength = tibiaLength;
    }
}
