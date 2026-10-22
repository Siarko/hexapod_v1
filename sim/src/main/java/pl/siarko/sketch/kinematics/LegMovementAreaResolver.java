package pl.siarko.sketch.kinematics;

import processing.core.PVector;


import static pl.siarko.robot.RobotGeometry.*;

public class LegMovementAreaResolver {

    //These constants can be pre-calculated since they relay on physical limitations (Leg lengths and servo angles)
    final private double TIBIA_SQARED = Math.pow(TIBIA_LENGTH, 2);
    final private double FEMUR_TIBIA_SQUARED = Math.pow(FEMUR_LENGTH+TIBIA_LENGTH,2);
    final private double MIN_LEG_LENGTH = Math.sqrt(Math.pow(FEMUR_LENGTH, 2)+TIBIA_SQARED - 2*FEMUR_LENGTH*TIBIA_LENGTH*Math.cos(Math.PI-SERVO_RANGE));
    final private double MIN_LEG_LENGTH_SQUARED = Math.pow(MIN_LEG_LENGTH, 2);
    final private double ROTATED_FEMUR_OFFSET_X = COXA_LENGTH+Math.cos(SERVO_RANGE/2)*FEMUR_LENGTH;
    final private double ROTATED_FEMUR_OFFSET_Y = Math.sin(SERVO_RANGE/2)*FEMUR_LENGTH;
    final private double MZ1 = -Math.sin(SERVO_RANGE/2)*TIBIA_LENGTH - Math.sin(-SERVO_RANGE/2)*FEMUR_LENGTH;
    final private double MZ2 = ROTATED_FEMUR_OFFSET_Y + Math.sqrt(Math.pow(TIBIA_LENGTH,2)- Math.pow(ROTATED_FEMUR_OFFSET_X,2));
    final private double MZO = (float) (Math.sin(SERVO_RANGE / 2) * FEMUR_LENGTH);


    /**
     * @param height
     * @return
     */
    public PVector getLengthBounds(float height){
        return this.getLengthBounds(height, 0);
    }
    /**
     * @param height Z position where 0 os level and negative values are below hexapod plane
     * @return Vector with X -> Minimal and Y -> Maximal lengths from (0,0)
     * Kind of ugly but I've just used preexisting object with multiple float fields.
     * It's a bunch of trigonometry to figure out bounding box for each height of the leg in one plane (y=0)
     */
    public PVector getLengthBounds(float height, float topOffset){
        PVector result = new PVector();
        //All math is semi optimized so no explanations here
        double TARGET_HEIGHT_SQUARED = Math.pow(height, 2);

        float minX, maxX;
        if(height > MZ1-topOffset){
            //AREA 1
            if(height > MZO-topOffset && height < MZO){
                minX = (float) (TIBIA_LENGTH+COXA_LENGTH+(Math.cos(SERVO_RANGE/2)*FEMUR_LENGTH));
            }else{
                float conditionedOffset = (height > MZO?0:topOffset);
                minX = (float) (Math.sqrt(TIBIA_SQARED - Math.pow(height - ROTATED_FEMUR_OFFSET_Y+conditionedOffset, 2)) + ROTATED_FEMUR_OFFSET_X);
            }
            float conditionedOffset = (height > -topOffset/2) ? topOffset : 0;
            maxX = (float) (COXA_LENGTH + Math.sqrt(Math.pow(FEMUR_LENGTH + TIBIA_LENGTH, 2) - Math.pow(Math.abs(height+conditionedOffset), 2)));
            if(maxX < minX){
                maxX = minX;
            }
        }else if(height > -MIN_LEG_LENGTH-topOffset){
            //AREA 2
            minX = COXA_LENGTH+(float) Math.sqrt(MIN_LEG_LENGTH_SQUARED - TARGET_HEIGHT_SQUARED);
            maxX = (float) (COXA_LENGTH+Math.sqrt(FEMUR_TIBIA_SQUARED - TARGET_HEIGHT_SQUARED));
        }else if(height > -MZ2) {
            //AREA 4
            minX = 0;
            maxX = (float) (COXA_LENGTH+Math.sqrt(FEMUR_TIBIA_SQUARED - TARGET_HEIGHT_SQUARED));
        }else{
            //AREA 5
            double xFar = ROTATED_FEMUR_OFFSET_X+Math.sqrt(TIBIA_SQARED - Math.pow(-height-ROTATED_FEMUR_OFFSET_Y, 2));
            minX = (float) (ROTATED_FEMUR_OFFSET_X-(xFar-ROTATED_FEMUR_OFFSET_X));
            maxX = (float) xFar;
        }
        result.x = minX;
        result.y = maxX;
        return result;
    }
}
