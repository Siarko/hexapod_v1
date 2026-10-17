package pl.siarko.sketch.kinematics.gait;

import pl.siarko.di.AutoDependency;
import pl.siarko.sketch.kinematics.gait.event.ILegMovedEvent;
import pl.siarko.sketch.models.HexLeg;
import processing.core.PVector;

import java.util.ArrayDeque;


public class ManualControlGait implements IGait {

    private HexLeg activeLeg = null;
    private PVector target = null;

    @AutoDependency
    MovementController movementController;

    private ArrayDeque<ILegMovedEvent> legMovedEventHandlers = new ArrayDeque<>();

    @Override
    public GaitController.GAIT_ID getId() {
        return GaitController.GAIT_ID.MANUAL;
    }

    @Override
    public boolean usesParableWalk() {
        return false;
    }

    @Override
    public void advance(PVector direction, float rotation, MovementController movementController) {
        if(this.target != null){
            activeLeg.move(target);
            this.broadcastEvent(target);
        }
    }

    public void useLeg(int legId) {
        this.activeLeg = movementController.getLeg(legId);
        this.target = null;
    }

    public HexLeg getActiveLeg() {
        return activeLeg;
    }

    public void setTarget(PVector target) {
        this.target = new PVector().set(target);
    }

    public PVector getTarget() {
        return target;
    }

    /**
     * @param handler gets new successful selected target
     */
    public void registerLegMovedEventHandler(ILegMovedEvent handler){
        this.legMovedEventHandlers.add(handler);
    }

    private void broadcastEvent(PVector target){
        for (ILegMovedEvent handler : this.legMovedEventHandlers) {
            handler.handle(target);
        }
    }

}
