package pl.siarko.sketch.kinematics.gait;

import pl.siarko.di.ObjectManager;
import pl.siarko.robot.RobotGeometry;
import pl.siarko.sketch.Config;
import pl.siarko.sketch.models.HexLeg;
import processing.core.PVector;


public class MovementController {

    /** Where the drawn legs start, before a gait poses them: the foot this far out along the leg frame's X, mm */
    private static final float INITIAL_FOOT_DISTANCE = 120f;

    private HexLeg[] legs = new HexLeg[RobotGeometry.LEG_COUNT];
    private boolean initialized = false;
    private ObjectManager objectManager;

    public MovementController(ObjectManager objectManager){
        this.objectManager = objectManager;
    }

    public void initialize(){
        if(!initialized){
            for(int i = 0; i < RobotGeometry.LEG_COUNT; i++){
                this.legs[i] = objectManager.create(HexLeg.class);
                this.legs[i].setBBColor(Config.colors[i]);
                this.legs[i].setMount(RobotGeometry.LEGS[i]);
                this.legs[i].move(new PVector(INITIAL_FOOT_DISTANCE, 0, 0));
            }
            initialized = true;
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
