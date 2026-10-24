package pl.siarko.sketch.models;

import pl.siarko.sketch.models.modelLoader.ModelLoader;
import pl.siarko.sketch.models.set.ModelSet;
import pl.siarko.sketch.models.set.PositionedModel;
import processing.core.PApplet;
import processing.core.PVector;

/**
 * One printed part of the robot's 3D model: its STL file, where it sits (mm) and how it is turned (degrees, X then Y
 * then Z - PositionedModel applies only positive angles) in its body / segment frame. The model as data (cleanup S-BIG -
 * it was ~130 lines of builder calls in HexBody / HexLeg).
 */
public record StlPart(String file, float x, float y, float z, float rxDeg, float ryDeg, float rzDeg) {

    public static StlPart at(String file, float x, float y, float z) {
        return new StlPart(file, x, y, z, 0, 0, 0);
    }

    public static StlPart at(String file, float x, float y, float z, float rxDeg, float ryDeg, float rzDeg) {
        return new StlPart(file, x, y, z, rxDeg, ryDeg, rzDeg);
    }

    /** The parts loaded, placed and turned, in this order (the drawing order) */
    public static ModelSet load(PApplet sketch, StlPart... parts) {
        ModelSet set = new ModelSet(sketch);
        for (StlPart p : parts) {
            set.addModel(new PositionedModel(sketch, ModelLoader.loadSTL(sketch, p.file))
                    .translate(new PVector(p.x, p.y, p.z))
                    .rotate(new PVector(PApplet.radians(p.rxDeg), PApplet.radians(p.ryDeg), PApplet.radians(p.rzDeg))));
        }
        return set;
    }
}
