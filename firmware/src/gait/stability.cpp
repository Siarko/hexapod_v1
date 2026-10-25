#include "stability.h"
#include "gaitProfile.h"
#include "gaitPlanner.h"
#include "frames.h"

namespace Gait {

    constexpr float Stability::SWAY_EXTRA;

    Stability::Stability(GaitPlanner& planner, const GaitConfig& config, int legCount)
        : planner(planner), config(config), legCount(legCount){}

    const SupportPolygon& Stability::support(){
        stance.clear();
        for(int i = 0; i < legCount; i++){
            if(planner.phase[i] == GaitPlanner::STANCE){
                stance.add(planner.footWorld[i][0], planner.footWorld[i][1]);
            }
        }
        stance.build();
        return stance;
    }

    float Stability::margin(){
        GAIT_PROFILE_SCOPE(STABILITY);
        planner.centreOfMass(planner.getPose(), com);
        return support().margin(com[0], com[1]);
    }

    float Stability::required() const {
        return planner.hasRaisedLegs() ? config.quadStabilityMargin : config.minStabilityMargin;
    }

    bool Stability::isStableWithout(int lifted){
        const BodyPose& pose = planner.getPose();
        without.clear();
        for(int i = 0; i < legCount; i++){
            if(i != lifted && planner.phase[i] == GaitPlanner::STANCE){
                without.add(planner.footWorld[i][0], planner.footWorld[i][1]);
            }
        }
        without.build();
        planner.centreOfMass(pose, com);
        if(without.margin(com[0], com[1]) < required()){
            return false;
        }
        // Where the centre of mass will be when the leg lands
        float c, s;
        pose.toWorldTrig(c, s);
        float dx = planner.commandVx * config.swingDuration;
        float dy = planner.commandVy * config.swingDuration;
        return without.margin(com[0] + dx * c - dy * s, com[1] + dx * s + dy * c) >= required();
    }

    float Stability::swayNeed(int lifted, float* direction){
        const BodyPose& pose = planner.getPose();
        without.clear();
        for(int i = 0; i < legCount; i++){
            if(i != lifted && planner.phase[i] == GaitPlanner::STANCE){
                without.add(planner.footWorld[i][0], planner.footWorld[i][1]);
            }else if(i != lifted && planner.phase[i] == GaitPlanner::SWING){
                // where it lands
                Frames::levelToWorld(pose, planner.swings[i].target[0], planner.swings[i].target[1], 0, landing);
                without.add(landing[0], landing[1]);
            }
        }
        without.build();
        int hull = without.getHullSize();
        if(hull < 3){
            return INFINITY;
        }
        planner.centreOfMass(pose, com);
        float c, s;
        pose.toWorldTrig(c, s);
        float qx = com[0] + (planner.commandVx * c - planner.commandVy * s) * config.swingDuration;
        float qy = com[1] + (planner.commandVx * s + planner.commandVy * c) * config.swingDuration;
        float worst = INFINITY;
        for(int e = 0; e < hull; e++){
            float ax = without.getHullX(e), ay = without.getHullY(e);
            float ex = without.getHullX((e + 1) % hull) - ax, ey = without.getHullY((e + 1) % hull) - ay;
            float length = (float)GaitMath::sqrt(ex * ex + ey * ey);
            if(length == 0){
                continue;
            }
            // counter-clockwise hull: inside on the left, the inward normal (-ey, ex)
            float distance = GaitMath::minf((ex * (com[1] - ay) - ey * (com[0] - ax)) / length,
                                            (ex * (qy - ay) - ey * (qx - ax)) / length);
            if(distance < worst){
                worst = distance;
                direction[0] = -ey / length;
                direction[1] = ex / length;
            }
        }
        return required() + SWAY_EXTRA - worst;
    }
}
