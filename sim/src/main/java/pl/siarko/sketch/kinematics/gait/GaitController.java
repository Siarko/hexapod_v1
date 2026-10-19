package pl.siarko.sketch.kinematics.gait;

import pl.siarko.di.AutoDependency;
import pl.siarko.di.ObjectManager;
import pl.siarko.sketch.Config;
import pl.siarko.sketch.models.HexLeg;
import processing.core.PApplet;
import processing.core.PVector;

import java.util.ArrayDeque;

public class GaitController {

    private ArrayDeque<IGait> gaitSet = new ArrayDeque<>();
    private IGait activeGait = null;
    private GAIT_ID previousGaitId = null;

    @AutoDependency
    private MovementController movementController;
    private ObjectManager objectManager;

    public static GaitController getInstance(){
        return ObjectManager.getInstance().get(GaitController.class);
    }

    public GaitController(ObjectManager objectManager){
        this.objectManager = objectManager;
    }

    public void registerGait(Class<? extends IGait> gaitClass){
        IGait gait = this.objectManager.get(gaitClass);
        this.gaitSet.add(gait);
    }
    public void registerGait(IGait gait){
        this.gaitSet.add(gait);
    }
    public void setActiveGait(GaitController.GAIT_ID gaitId){
        if(this.activeGait != null){
            this.previousGaitId = this.activeGait.getId();
        }
        this.activeGait = this.getGaitById(gaitId);
    }
    public boolean setGaitToPrevious(){
        if(this.previousGaitId == null){
            return false;
        }
        this.setActiveGait(this.previousGaitId);
        return true;
    }
    public IGait getActiveGait(){
        return this.activeGait;
    }
    public IGait getGaitById(GAIT_ID gaitId){
        for(IGait gait: gaitSet){
            if(gait.getId().equals(gaitId)){
                return gait;
            }
        }
        return null;
    }

    public MovementController getMovementController() {
        return movementController;
    }

    public void advance(PVector target, float rotation){
        if(this.activeGait != null){
            this.activeGait.advance(target, rotation, movementController);
        }
    }

    public enum GAIT_ID{
        MANUAL, TRIPOD, QUAD, FREE, ROBOT, REPLAY
    }
}
