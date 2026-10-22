package pl.siarko.sketch.kinematics.gait;

import pl.siarko.di.AutoDependency;
import pl.siarko.di.ObjectManager;
import processing.core.PVector;

import java.util.ArrayDeque;

public class GaitController {

    private ArrayDeque<IGait> gaitSet = new ArrayDeque<>();
    private IGait activeGait = null;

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
        this.activeGait = this.getGaitById(gaitId);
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
        MANUAL, FREE, ROBOT, REPLAY
    }
}
