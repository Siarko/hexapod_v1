package pl.siarko.sketch.kinematics.gait.event;

import processing.core.PVector;

public interface ILegMovedEvent {
    void handle(PVector target);
}
