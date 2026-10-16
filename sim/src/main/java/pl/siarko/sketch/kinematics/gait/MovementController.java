package pl.siarko.sketch.kinematics.gait;

import pl.siarko.di.ObjectManager;
import pl.siarko.sketch.Config;
import pl.siarko.sketch.models.HexLeg;
import processing.core.PApplet;

import java.awt.*;

public class MovementController {

    private HexLeg[] legs = new HexLeg[Config.LEG_COUNT];
    private boolean initialized = false;
    private ObjectManager objectManager;

    public MovementController(ObjectManager objectManager){
        this.objectManager = objectManager;
    }

    public void initialize(){
        if(!initialized){
            for(int i = 0; i < Config.LEG_COUNT; i++){
                this.legs[i] = objectManager.create(HexLeg.class);
                this.legs[i].setBBColor(Config.colors[i]);
                this.legs[i].setDrawingTranslations(Config.legDrawingTranslations[i]);
                this.legs[i].setDrawingRotations(Config.legDrawingRotations[i]);
                this.legs[i].setOriginRotation(Config.legOriginRotations[i]);
                this.legs[i].move(Config.initialLegPosition[i]);
            }
        }
    }

    public void loadModels(){
        initialize();
        for (HexLeg leg : legs) {
            leg.loadModels();
        }
    }

    public HexLeg getLeg(int id){
        if(id < legs.length){
            return this.legs[id];
        }
        return null;
    }

    public HexLeg[] getAllLegs(){
        return this.legs;
    }
}
